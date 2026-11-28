// Synthetic LD2450 for bench work. Scripted "behind the wall" scenario on a
// 16 s loop, reproducing what the real module does:
//   player 1  walks left->right 4.5 m out (0-6 s), stops (6-10 s; a static
//             person drops out of the LD2450, so nothing is reported and the
//             tracker's last-known marker takes over), then advances on the
//             operator diagonally (10-16 s).
//   player 2  patrols slowly ~6.5 m out the whole time.
#include <math.h>

#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sim_radar.h"

#define SIM_PERIOD_MS 100
#define SIM_LOOP_S 16.0f

static sim_radar_cb_t sim_callback;
static void *sim_context;

static float lerp(float a, float b, float t) {
    return a + (b - a) * t;
}

static void sim_task(void *arg) {
    (void)arg;
    float t = 0.0f;
    float prev_range[2] = {0};
    while (true) {
        airsoft_radar_frame_t frame = {0};
        frame.updated_us = (uint64_t)esp_timer_get_time();
        const float phase = fmodf(t, SIM_LOOP_S);
        // Small deterministic jitter, like real range/angle noise.
        const float jx = 0.04f * sinf(t * 7.3f);
        const float jy = 0.05f * sinf(t * 5.1f + 1.0f);

        float x1 = 0.0f;
        float y1 = 0.0f;
        bool p1_moving = true;
        if (phase < 6.0f) {
            x1 = lerp(-2.0f, 1.0f, phase / 6.0f);
            y1 = 4.5f;
        } else if (phase < 10.0f) {
            p1_moving = false;  // standing still behind cover
        } else {
            const float k = (phase - 10.0f) / 6.0f;
            x1 = lerp(1.0f, -0.6f, k);
            y1 = lerp(4.5f, 2.6f, k);
        }
        const float x2 = -1.2f + 0.6f * sinf(t * 0.5f);
        const float y2 = 6.5f + 0.2f * cosf(t * 0.37f);
        const float xs[2] = {x1 + jx, x2 - jy};
        const float ys[2] = {y1 + jy, y2 + jx};
        const bool present[2] = {p1_moving, true};
        for (int p = 0; p < 2; ++p) {
            if (!present[p]) {
                prev_range[p] = 0.0f;
                continue;
            }
            // Doppler-style speed from the change in range (m/s, + = receding).
            const float r = hypotf(xs[p], ys[p]);
            const float speed = prev_range[p] > 0.0f
                ? (r - prev_range[p]) / (SIM_PERIOD_MS / 1000.0f)
                : 0.0f;
            prev_range[p] = r;
            frame.targets[frame.count++] = (airsoft_target_t){
                .x_m = xs[p], .y_m = ys[p], .speed_mps = speed, .valid = true};
        }

        if (sim_callback) {
            sim_callback(&frame, sim_context);
        }
        t += SIM_PERIOD_MS / 1000.0f;
        vTaskDelay(pdMS_TO_TICKS(SIM_PERIOD_MS));
    }
}

esp_err_t sim_radar_start(sim_radar_cb_t callback, void *context) {
    if (!callback) {
        return ESP_ERR_INVALID_ARG;
    }
    sim_callback = callback;
    sim_context = context;
    if (xTaskCreate(sim_task, "sim_radar", 3072, NULL, 4, NULL) != pdPASS) {
        sim_callback = NULL;
        sim_context = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
