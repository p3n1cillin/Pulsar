#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "radar_overlay.h"
#include "target_tracker.h"

#define ASSERT_TRUE(condition) assert_true((condition), #condition, __LINE__)
#define ASSERT_NEAR(actual, expected, tolerance) \
    assert_near((actual), (expected), (tolerance), #actual, __LINE__)

static void assert_true(bool condition, const char *expression, int line) {
    if (!condition) {
        fprintf(stderr, "line %d: assertion failed: %s\n", line, expression);
        exit(EXIT_FAILURE);
    }
}

static void assert_near(
    float actual,
    float expected,
    float tolerance,
    const char *expression,
    int line) {
    if (fabsf(actual - expected) > tolerance) {
        fprintf(stderr, "line %d: %s was %.4f, expected %.4f +/- %.4f\n",
                line, expression, actual, expected, tolerance);
        exit(EXIT_FAILURE);
    }
}

static target_tracker_config_t test_config(void) {
    const target_tracker_config_t config = {
        .radar_position_gate_m = 1.2f,
        .camera_bearing_gate_deg = 12.0f,
        .radar_half_fov_deg = 45.0f,
        .min_range_m = 1.2f,
        .max_range_m = 8.0f,
        .radar_boresight_deg = 0.0f,
        .radar_hold_ms = 500,
        .camera_hold_ms = 400,
        .coast_ms = 1600,
        .memory_ms = 0,
        .confirm_hits = 1,
    };
    return config;
}

static airsoft_radar_frame_t radar_frame(float x_m, float y_m, uint64_t now_us) {
    airsoft_radar_frame_t frame = {0};
    frame.count = 1;
    frame.updated_us = now_us;
    frame.targets[0] = (airsoft_target_t){.x_m = x_m, .y_m = y_m, .valid = true};
    return frame;
}

static airsoft_camera_frame_t camera_frame(float bearing_deg, uint64_t now_us) {
    airsoft_camera_frame_t frame = {0};
    frame.count = 1;
    frame.updated_us = now_us;
    frame.detections[0] = (airsoft_camera_detection_t){
        .bearing_deg = bearing_deg,
        .confidence = 0.8f,
        .center_x = 160,
        .center_y = 100,
        .width = 30,
        .height = 60,
        .valid = true,
    };
    return frame;
}

static void test_radar_tracking_and_coasting(void) {
    target_tracker_t tracker;
    const target_tracker_config_t config = test_config();
    target_tracker_init(&tracker, &config);

    airsoft_track_frame_t output;
    airsoft_radar_frame_t radar = radar_frame(0.0f, 4.0f, 1000000);
    target_tracker_update(&tracker, &radar, NULL, 1000000, &output);
    ASSERT_TRUE(output.count == 1);
    const uint8_t id = output.tracks[0].id;
    ASSERT_TRUE(id != 0);
    ASSERT_TRUE(output.tracks[0].source_flags == AIRSOFT_TRACK_SOURCE_RADAR);

    radar = radar_frame(0.2f, 4.0f, 1100000);
    target_tracker_update(&tracker, &radar, NULL, 1100000, &output);
    ASSERT_TRUE(output.count == 1 && output.tracks[0].id == id);
    ASSERT_TRUE(output.tracks[0].velocity_x_mps > 0.0f);

    target_tracker_update(&tracker, NULL, NULL, 1700000, &output);
    ASSERT_TRUE(output.count == 1);
    ASSERT_TRUE(output.tracks[0].source_flags == AIRSOFT_TRACK_SOURCE_PREDICTED);

    target_tracker_update(&tracker, NULL, NULL, 2800000, &output);
    ASSERT_TRUE(output.count == 0);
}

static void test_camera_confirmation_and_count_clamp(void) {
    target_tracker_t tracker;
    const target_tracker_config_t config = test_config();
    target_tracker_init(&tracker, &config);

    airsoft_track_frame_t output;
    airsoft_camera_frame_t camera = camera_frame(5.0f, 1000000);
    camera.count = UINT8_MAX;
    target_tracker_update(&tracker, NULL, &camera, 1000000, &output);
    ASSERT_TRUE(output.count == 0);

    camera.count = 1;
    target_tracker_update(&tracker, NULL, &camera, 1100000, &output);
    ASSERT_TRUE(output.count == 1);
    ASSERT_TRUE(!output.tracks[0].range_valid);
    ASSERT_TRUE(output.tracks[0].source_flags == AIRSOFT_TRACK_SOURCE_CAMERA);
}

static void test_sensor_fusion_and_filtering(void) {
    target_tracker_t tracker;
    const target_tracker_config_t config = test_config();
    target_tracker_init(&tracker, &config);

    airsoft_track_frame_t output;
    airsoft_radar_frame_t radar = radar_frame(0.0f, 4.0f, 1000000);
    airsoft_camera_frame_t camera = camera_frame(1.0f, 1000000);
    target_tracker_update(&tracker, &radar, &camera, 1000000, &output);
    ASSERT_TRUE(output.count == 1);
    ASSERT_TRUE((output.tracks[0].source_flags & AIRSOFT_TRACK_SOURCE_RADAR) != 0);
    ASSERT_TRUE((output.tracks[0].source_flags & AIRSOFT_TRACK_SOURCE_CAMERA) != 0);

    target_tracker_init(&tracker, &config);
    radar = radar_frame(0.0f, 0.5f, 2000000);
    target_tracker_update(&tracker, &radar, NULL, 2000000, &output);
    ASSERT_TRUE(output.count == 0);
    radar = radar_frame(5.0f, 1.0f, 2100000);
    target_tracker_update(&tracker, &radar, NULL, 2100000, &output);
    ASSERT_TRUE(output.count == 0);
}

static void test_track_ids_do_not_collide_after_wrap(void) {
    target_tracker_t tracker;
    const target_tracker_config_t config = test_config();
    target_tracker_init(&tracker, &config);
    tracker.next_id = 1;
    tracker.slots[0] = (target_tracker_slot_t){
        .active = true,
        .range_valid = true,
        .id = 1,
        .x_m = -5.0f,
        .y_m = 4.0f,
        .created_us = 1000000,
        .last_predict_us = 1000000,
        .last_seen_us = 1000000,
    };

    airsoft_track_frame_t output;
    const airsoft_radar_frame_t radar = radar_frame(0.0f, 4.0f, 1000000);
    target_tracker_update(&tracker, &radar, NULL, 1000000, &output);
    ASSERT_TRUE(output.count == 1);
    ASSERT_TRUE(output.tracks[0].id == 2);
}

static void test_overlay_projection_and_reset(void) {
    airsoft_track_frame_t tracks = {0};
    tracks.count = 1;
    tracks.tracks[0] = (airsoft_track_t){
        .id = 7,
        .source_flags = AIRSOFT_TRACK_SOURCE_RADAR,
        .range_m = 4.0f,
        .bearing_deg = 0.0f,
        .confidence = 0.9f,
        .range_valid = true,
        .valid = true,
    };
    airsoft_overlay_t overlay;
    memset(&overlay, 0xA5, sizeof(overlay));
    radar_overlay_project(&tracks, 320, 240, 66.0f, 8.0f, &overlay);
    ASSERT_TRUE(overlay.count == 1);
    ASSERT_TRUE(overlay.blips[0].track_id == 7);
    ASSERT_NEAR((float)overlay.blips[0].x, 160.0f, 1.0f);
    ASSERT_NEAR((float)overlay.blips[0].y, 120.0f, 1.0f);
    ASSERT_TRUE(!overlay.blips[0].offscreen);
    ASSERT_TRUE(!overlay.blips[1].valid);

    tracks.tracks[0].bearing_deg = 50.0f;
    radar_overlay_project(&tracks, 320, 240, 66.0f, 8.0f, &overlay);
    ASSERT_TRUE(overlay.blips[0].offscreen);
    radar_overlay_project(&tracks, 320, 240, 66.0f, 8.0f, NULL);
}

static void test_confirmation_suppresses_single_frame_ghosts(void) {
    target_tracker_t tracker;
    target_tracker_config_t config = test_config();
    config.confirm_hits = 2;
    target_tracker_init(&tracker, &config);

    airsoft_track_frame_t output;
    airsoft_radar_frame_t radar = radar_frame(1.0f, 5.0f, 1000000);
    target_tracker_update(&tracker, &radar, NULL, 1000000, &output);
    ASSERT_TRUE(output.count == 0);  // one hit: could be a wall reflection

    radar = radar_frame(1.05f, 5.0f, 1100000);
    target_tracker_update(&tracker, &radar, NULL, 1100000, &output);
    ASSERT_TRUE(output.count == 1);

    // A single radar hit that the camera also sees is shown immediately.
    target_tracker_init(&tracker, &config);
    radar = radar_frame(0.0f, 4.0f, 2000000);
    airsoft_camera_frame_t camera = camera_frame(0.5f, 2000000);
    target_tracker_update(&tracker, &radar, &camera, 2000000, &output);
    ASSERT_TRUE(output.count == 1);
}

static void test_last_known_position_after_player_stops(void) {
    target_tracker_t tracker;
    target_tracker_config_t config = test_config();
    config.memory_ms = 3000;
    target_tracker_init(&tracker, &config);

    // Player walks right at ~1.5 m/s behind cover, then stops: the LD2450
    // reports movers only, so the frames simply stop arriving.
    airsoft_track_frame_t output;
    uint64_t t = 1000000;
    for (int i = 0; i < 10; ++i, t += 100000) {
        airsoft_radar_frame_t radar = radar_frame(-1.0f + 0.15f * (float)i, 4.0f, t);
        target_tracker_update(&tracker, &radar, NULL, t, &output);
    }
    ASSERT_TRUE(output.count == 1);
    const uint8_t id = output.tracks[0].id;
    const float stop_x = output.tracks[0].x_m;
    const uint64_t last_seen = t - 100000;

    // Coasting: velocity decays, so the estimate settles close to where the
    // player stopped instead of running on at walking pace.
    for (uint64_t dt = 100000; dt <= 1500000; dt += 100000) {
        target_tracker_update(&tracker, NULL, NULL, last_seen + dt, &output);  // ~10 fps
    }
    ASSERT_TRUE(output.count == 1);
    ASSERT_TRUE(output.tracks[0].source_flags == AIRSOFT_TRACK_SOURCE_PREDICTED);
    ASSERT_TRUE(output.tracks[0].x_m - stop_x < 1.2f);  // undamped would be ~2.2 m

    // Past the coast window: frozen last-known position with its age.
    target_tracker_update(&tracker, NULL, NULL, last_seen + 2000000, &output);
    ASSERT_TRUE(output.count == 1);
    ASSERT_TRUE(output.tracks[0].source_flags == AIRSOFT_TRACK_SOURCE_MEMORY);
    ASSERT_TRUE(output.tracks[0].id == id);
    const float frozen_x = output.tracks[0].x_m;
    ASSERT_TRUE(output.tracks[0].unseen_ms >= 1999 && output.tracks[0].unseen_ms <= 2001);
    target_tracker_update(&tracker, NULL, NULL, last_seen + 4000000, &output);
    ASSERT_TRUE(output.count == 1);
    ASSERT_NEAR(output.tracks[0].x_m, frozen_x, 0.0001f);

    // The player moves again nearby: same ID, position snaps to the new fix
    // with no velocity spike from the long gap.
    airsoft_radar_frame_t radar = radar_frame(frozen_x + 0.4f, 4.1f, last_seen + 4100000);
    target_tracker_update(&tracker, &radar, NULL, last_seen + 4100000, &output);
    ASSERT_TRUE(output.count == 1);
    ASSERT_TRUE(output.tracks[0].id == id);
    ASSERT_TRUE(output.tracks[0].source_flags == AIRSOFT_TRACK_SOURCE_RADAR);
    ASSERT_NEAR(output.tracks[0].x_m, frozen_x + 0.4f, 0.01f);
    ASSERT_NEAR(output.tracks[0].velocity_x_mps, 0.0f, 0.001f);

    // Memory expires coast + memory after the last observation.
    target_tracker_init(&tracker, &config);
    radar = radar_frame(0.0f, 4.0f, 1000000);
    target_tracker_update(&tracker, &radar, NULL, 1000000, &output);
    target_tracker_update(&tracker, NULL, NULL, 1000000 + 4500000, &output);
    ASSERT_TRUE(output.count == 1);
    target_tracker_update(&tracker, NULL, NULL, 1000000 + 4700000, &output);
    ASSERT_TRUE(output.count == 0);
}

static void test_camera_only_tracks_get_no_memory(void) {
    target_tracker_t tracker;
    target_tracker_config_t config = test_config();
    config.memory_ms = 5000;
    target_tracker_init(&tracker, &config);
    airsoft_track_frame_t output;
    airsoft_camera_frame_t camera = camera_frame(3.0f, 1000000);
    target_tracker_update(&tracker, NULL, &camera, 1000000, &output);
    camera = camera_frame(3.0f, 1100000);
    target_tracker_update(&tracker, NULL, &camera, 1100000, &output);
    ASSERT_TRUE(output.count == 1);
    // No range means no meaningful position to remember.
    target_tracker_update(&tracker, NULL, NULL, 1100000 + 1700000, &output);
    ASSERT_TRUE(output.count == 0);
}

int main(void) {
    test_radar_tracking_and_coasting();
    test_camera_confirmation_and_count_clamp();
    test_sensor_fusion_and_filtering();
    test_track_ids_do_not_collide_after_wrap();
    test_overlay_projection_and_reset();
    test_confirmation_suppresses_single_frame_ghosts();
    test_last_known_position_after_player_stops();
    test_camera_only_tracks_get_no_memory();
    puts("tracking tests passed");
    return EXIT_SUCCESS;
}
