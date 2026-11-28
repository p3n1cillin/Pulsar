#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "camera_motion.h"
#include "ld2450.h"
#include "radar_overlay.h"
#include "scope_camera.h"
#include "scope_controls.h"
#include "scope_types.h"
#include "scope_ui.h"
#include "sim_radar.h"
#include "target_tracker.h"
#include "web_stream.h"

static const char *TAG = "airsoft_scope";

static airsoft_radar_frame_t latest_frame;
static SemaphoreHandle_t radar_lock;
static target_tracker_t player_tracker;
static camera_motion_state_t camera_motion;
static uint64_t last_radar_processed_us;
static uint64_t last_serial_preview_us;
static uint64_t last_radar_frame_us;

// LD2450 streams ~10 frames/s even with no targets, so silence means a wiring,
// power or baud fault. Give the module a moment to boot before flagging it.
#define RADAR_BOOT_GRACE_US 3000000ULL

static bool radar_link_lost(uint64_t last_frame_us, uint64_t now_us) {
#if CONFIG_AIRSOFT_SCOPE_MODE_LIVE
    if (last_frame_us == 0) {
        return now_us > RADAR_BOOT_GRACE_US;
    }
    return now_us - last_frame_us >
        (uint64_t)CONFIG_AIRSOFT_RADAR_LINK_TIMEOUT_MS * 1000ULL;
#else
    (void)last_frame_us;
    (void)now_us;
    return false;
#endif
}

// Pull operator settings, push boresight changes into the tracker, and build
// the HUD for this frame. Runs on the render task, which owns the tracker.
static void prepare_frame_controls(uint64_t now_us, scope_hud_t *hud, bool *declutter,
                                   bool *plan_view) {
    static int16_t applied_boresight_decideg = INT16_MIN;
    scope_controls_status_t status;
    scope_controls_get(&status);
    if (status.settings.boresight_decideg != applied_boresight_decideg) {
        applied_boresight_decideg = status.settings.boresight_decideg;
        target_tracker_set_boresight(
            &player_tracker, (float)applied_boresight_decideg / 10.0f);
    }
    *hud = (scope_hud_t){
        .radar_lost = radar_link_lost(last_radar_frame_us, now_us),
        .blink_phase = ((now_us / 250000ULL) & 1ULL) != 0,
        .calibrating = status.settings.calibrating,
        .boresight_deg = (float)status.settings.boresight_decideg / 10.0f,
        .declutter = status.settings.declutter,
        .battery_valid = status.battery_valid,
        .battery_percent = status.battery_percent,
        .plan_view = status.settings.plan_view && !status.settings.calibrating,
    };
    // Calibration needs every contact visible; declutter only applies outside it.
    *declutter = status.settings.declutter && !status.settings.calibrating;
    *plan_view = hud->plan_view;
}

static void on_radar_frame(const airsoft_radar_frame_t *frame, void *context) {
    (void)context;
    if (!frame || !radar_lock) {
        return;
    }
    if (xSemaphoreTake(radar_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
        latest_frame = *frame;
        xSemaphoreGive(radar_lock);
    }
}

static void copy_latest_frame(airsoft_radar_frame_t *dest) {
    if (!dest || !radar_lock) {
        return;
    }
    if (xSemaphoreTake(radar_lock, pdMS_TO_TICKS(20)) == pdTRUE) {
        *dest = latest_frame;
        xSemaphoreGive(radar_lock);
    }
}

// Declutter for the plan view: same rule as radar_overlay_declutter.
static void declutter_tracks(airsoft_track_frame_t *tracks) {
    uint8_t kept = 0;
    for (uint8_t i = 0; i < tracks->count; ++i) {
        const uint8_t flags = tracks->tracks[i].source_flags;
        const bool radar = (flags & AIRSOFT_TRACK_SOURCE_RADAR) != 0;
        if (tracks->tracks[i].valid && radar) {
            tracks->tracks[kept++] = tracks->tracks[i];
        }
    }
    tracks->count = kept;
}

static void render_task(void *arg) {
    (void)arg;
    const TickType_t frame_delay = pdMS_TO_TICKS(
        scope_camera_ready() ? CONFIG_AIRSOFT_FRAME_PERIOD_MS : 100);
    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        airsoft_radar_frame_t frame = {0};
        airsoft_camera_frame_t camera_frame = {0};
        airsoft_track_frame_t tracks = {0};
        airsoft_overlay_t overlay = {0};
        copy_latest_frame(&frame);
        const uint64_t now_us = (uint64_t)esp_timer_get_time();
        const bool radar_is_new =
            frame.updated_us != 0 && frame.updated_us != last_radar_processed_us;
        if (radar_is_new) {
            last_radar_processed_us = frame.updated_us;
        }
        if (frame.updated_us != 0) {
            last_radar_frame_us = frame.updated_us;
        }
        scope_hud_t hud;
        bool declutter = false;
        bool plan_view = false;
        prepare_frame_controls(now_us, &hud, &declutter, &plan_view);

        int width = CONFIG_AIRSOFT_DISPLAY_WIDTH;
        int height = CONFIG_AIRSOFT_DISPLAY_HEIGHT;
        uint16_t *live_pixels = NULL;
        const bool have_camera = scope_camera_grab_rgb565(&live_pixels, &width, &height);

        if (have_camera) {
            camera_motion_process(
                &camera_motion, live_pixels, width, height,
                (float)CONFIG_AIRSOFT_CAMERA_HFOV_DEG, now_us, &camera_frame);
        }
        target_tracker_update(
            &player_tracker,
            radar_is_new ? &frame : NULL,
            have_camera ? &camera_frame : NULL,
            now_us,
            &tracks);

        if (have_camera) {
            // Radar contacts become person silhouettes at their true spot in
            // the image, so a player behind a wall is drawn where they stand.
            radar_overlay_project_camera(
                &tracks, width, height, (float)CONFIG_AIRSOFT_CAMERA_HFOV_DEG,
                (float)CONFIG_AIRSOFT_CAMERA_HEIGHT_CM / 100.0f, &overlay);
            hud.hidden_count = radar_overlay_count_hidden(&overlay);
        } else {
            radar_overlay_project(
                &tracks, CONFIG_AIRSOFT_DISPLAY_WIDTH, CONFIG_AIRSOFT_DISPLAY_HEIGHT,
                (float)CONFIG_AIRSOFT_CAMERA_HFOV_DEG, (float)CONFIG_AIRSOFT_MAX_RANGE_M,
                &overlay);
        }
        if (declutter) {
            radar_overlay_declutter(&overlay);
        }

        if (plan_view) {
            if (have_camera) {
                scope_camera_release();  // motion was already extracted
            }
            if (declutter) {
                declutter_tracks(&tracks);
            }
            scope_ui_render_plan(&tracks, &hud);
        } else if (have_camera) {
            scope_ui_composite(&overlay, &hud, live_pixels, width, height);
            scope_camera_release();
        } else {
            scope_ui_render_scope(&overlay, &hud);
        }

#if CONFIG_AIRSOFT_SERIAL_PREVIEW
        if (now_us - last_serial_preview_us >=
            (uint64_t)CONFIG_AIRSOFT_SERIAL_PREVIEW_PERIOD_MS * 1000ULL) {
            scope_ui_serial_preview(&overlay);
            last_serial_preview_us = now_us;
        }
#endif
        xTaskDelayUntil(&last_wake, frame_delay);
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "Airsoft scope: radar contacts overlaid on live feed");

    radar_lock = xSemaphoreCreateMutex();
    if (!radar_lock) {
        ESP_LOGE(TAG, "unable to allocate radar frame lock");
        return;
    }
    ESP_ERROR_CHECK(scope_ui_init(CONFIG_AIRSOFT_DISPLAY_WIDTH, CONFIG_AIRSOFT_DISPLAY_HEIGHT));
    if (scope_controls_init() != ESP_OK) {
        ESP_LOGW(TAG, "controls unavailable; using saved/default settings");
    }
    if (scope_camera_init() != ESP_OK) {
        ESP_LOGW(TAG, "camera unavailable; using radar-only scope view");
    }
    camera_motion_init(&camera_motion);
    const target_tracker_config_t tracker_config = {
        .radar_position_gate_m = (float)CONFIG_AIRSOFT_TRACK_RADAR_GATE_CM / 100.0f,
        .camera_bearing_gate_deg = (float)CONFIG_AIRSOFT_TRACK_CAMERA_GATE_DEG,
        .radar_half_fov_deg = (float)CONFIG_AIRSOFT_RADAR_HFOV_DEG * 0.5f,
        .min_range_m = (float)CONFIG_AIRSOFT_MIN_RANGE_M / 100.0f,
        .max_range_m = (float)CONFIG_AIRSOFT_MAX_RANGE_M,
        .radar_boresight_deg = (float)CONFIG_AIRSOFT_RADAR_BORESIGHT_OFFSET_DEG,
        .radar_hold_ms = CONFIG_AIRSOFT_TRACK_RADAR_HOLD_MS,
        .camera_hold_ms = CONFIG_AIRSOFT_TRACK_CAMERA_HOLD_MS,
        .coast_ms = CONFIG_AIRSOFT_TRACK_COAST_MS,
        .memory_ms = CONFIG_AIRSOFT_TRACK_MEMORY_MS,
        .confirm_hits = CONFIG_AIRSOFT_TRACK_CONFIRM_HITS,
    };
    target_tracker_init(&player_tracker, &tracker_config);

#if CONFIG_AIRSOFT_SCOPE_MODE_SIMULATION
    ESP_LOGI(TAG, "Radar source: simulation (swap to live LD2450 when wired)");
    ESP_ERROR_CHECK(sim_radar_start(on_radar_frame, NULL));
#else
    ESP_LOGI(TAG, "Radar source: LD2450 UART");
    const ld2450_config_t radar_cfg = {
        .callback = on_radar_frame,
        .context = NULL,
    };
    ESP_ERROR_CHECK(ld2450_init(&radar_cfg));
#endif

    const esp_err_t stream_err = web_stream_start();  // no-op unless enabled
    if (stream_err != ESP_OK) {
        ESP_LOGW(TAG, "debug stream unavailable: %s", esp_err_to_name(stream_err));
    }

    if (xTaskCreate(render_task, "composite", 8192, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "unable to create compositor task");
        return;
    }
    ESP_LOGI(
        TAG,
        "Pipeline: camera motion + LD2450 -> persistent player tracks -> %s",
        scope_camera_ready() ? "live camera frame" : "serial preview until S3-CAM enabled");
}
