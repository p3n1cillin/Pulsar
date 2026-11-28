#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "camera_model.h"
#include "overlay_draw.h"
#include "radar_overlay.h"

#define ASSERT_TRUE(condition) assert_true((condition), #condition, __LINE__)
#define ASSERT_NEAR(actual, expected, tolerance) \
    assert_near((actual), (expected), (tolerance), #actual, __LINE__)

#define W 320
#define H 240

static void assert_true(bool condition, const char *expression, int line) {
    if (!condition) {
        fprintf(stderr, "line %d: assertion failed: %s\n", line, expression);
        exit(EXIT_FAILURE);
    }
}

static void assert_near(
    float actual, float expected, float tolerance, const char *expression, int line) {
    if (fabsf(actual - expected) > tolerance) {
        fprintf(stderr, "line %d: %s was %.4f, expected %.4f +/- %.4f\n",
                line, expression, actual, expected, tolerance);
        exit(EXIT_FAILURE);
    }
}

static airsoft_track_frame_t one_track(float bearing_deg, uint8_t flags) {
    airsoft_track_frame_t tracks = {0};
    tracks.count = 1;
    tracks.tracks[0] = (airsoft_track_t){
        .id = 3,
        .source_flags = flags,
        .range_m = 4.0f,
        .bearing_deg = bearing_deg,
        .confidence = 0.8f,
        .range_valid = true,
        .valid = true,
    };
    return tracks;
}

static void test_camera_model_round_trip(void) {
    for (float bearing = -32.0f; bearing <= 32.0f; bearing += 4.0f) {
        float x = 0.0f;
        ASSERT_TRUE(camera_model_bearing_to_x(bearing, W, 66.0f, &x));
        ASSERT_NEAR(camera_model_x_to_bearing(x, W, 66.0f), bearing, 0.01f);
    }
    // Half the HFOV lands exactly on the frame edge.
    float edge = 0.0f;
    camera_model_bearing_to_x(33.0f, W, 66.0f, &edge);
    ASSERT_NEAR(edge, (float)W, 0.01f);
    float behind = 0.0f;
    ASSERT_TRUE(!camera_model_bearing_to_x(95.0f, W, 66.0f, &behind));
    ASSERT_TRUE(behind > (float)W);
    ASSERT_TRUE(!camera_model_bearing_to_x(-120.0f, W, 66.0f, &behind));
    ASSERT_TRUE(behind < 0.0f);
}

static void test_off_axis_projection_is_rectilinear(void) {
    airsoft_overlay_t overlay;
    airsoft_track_frame_t tracks = one_track(25.0f, AIRSOFT_TRACK_SOURCE_RADAR);
    radar_overlay_project(&tracks, W, H, 66.0f, 8.0f, &overlay);
    // Pinhole: 160 + f * tan(25 deg), f = 160 / tan(33 deg) -> ~274.9 px.
    // The old linear mapping put this at ~281 px.
    ASSERT_NEAR((float)overlay.blips[0].x, 274.9f, 1.0f);
    ASSERT_TRUE(!overlay.blips[0].offscreen);

    tracks = one_track(-25.0f, AIRSOFT_TRACK_SOURCE_RADAR);
    radar_overlay_project(&tracks, W, H, 66.0f, 8.0f, &overlay);
    ASSERT_NEAR((float)overlay.blips[0].x, 45.1f, 1.0f);

    // Beyond 90 deg must not wrap around through tan() onto the screen.
    tracks = one_track(-100.0f, AIRSOFT_TRACK_SOURCE_RADAR);
    radar_overlay_project(&tracks, W, H, 66.0f, 8.0f, &overlay);
    ASSERT_TRUE(overlay.blips[0].offscreen);
    ASSERT_TRUE(overlay.blips[0].x < W / 2);
}

static void test_declutter_keeps_live_radar_contacts(void) {
    airsoft_track_frame_t tracks = {0};
    const uint8_t flags[4] = {
        AIRSOFT_TRACK_SOURCE_CAMERA,
        AIRSOFT_TRACK_SOURCE_RADAR,
        AIRSOFT_TRACK_SOURCE_RADAR | AIRSOFT_TRACK_SOURCE_PREDICTED,
        AIRSOFT_TRACK_SOURCE_RADAR | AIRSOFT_TRACK_SOURCE_CAMERA,
    };
    tracks.count = 4;
    for (int i = 0; i < 4; ++i) {
        const airsoft_track_frame_t single = one_track(0.0f, flags[i]);
        tracks.tracks[i] = single.tracks[0];
        tracks.tracks[i].id = (uint8_t)(i + 1);
    }
    airsoft_overlay_t overlay;
    radar_overlay_project(&tracks, W, H, 66.0f, 8.0f, &overlay);
    ASSERT_TRUE(overlay.count == 4);
    radar_overlay_declutter(&overlay);
    ASSERT_TRUE(overlay.count == 2);
    ASSERT_TRUE(overlay.blips[0].track_id == 2);
    ASSERT_TRUE(overlay.blips[1].track_id == 4);
    ASSERT_TRUE(!overlay.blips[2].valid && !overlay.blips[3].valid);
    radar_overlay_declutter(NULL);
}

static int count_changed(const uint16_t *fb, int n, uint16_t background) {
    int changed = 0;
    for (int i = 0; i < n; ++i) {
        changed += fb[i] != background;
    }
    return changed;
}

static void test_hud_draws_and_stays_in_bounds(void) {
    // Guard bands before/after the framebuffer catch any out-of-bounds write.
    enum { GUARD = 512 };
    uint16_t *mem = malloc(sizeof(uint16_t) * (W * H + 2 * GUARD));
    ASSERT_TRUE(mem != NULL);
    for (int i = 0; i < W * H + 2 * GUARD; ++i) mem[i] = 0x1234;
    uint16_t *fb = mem + GUARD;

    scope_hud_t hud = {0};
    overlay_draw_hud(fb, W, H, &hud);
    ASSERT_TRUE(count_changed(fb, W * H, 0x1234) == 0);  // nothing to show

    hud = (scope_hud_t){
        .radar_lost = true,
        .blink_phase = true,
        .calibrating = true,
        .boresight_deg = -2.5f,
        .declutter = true,
        .battery_valid = true,
        .battery_percent = 64,
    };
    overlay_draw_hud(fb, W, H, &hud);
    ASSERT_TRUE(count_changed(fb, W * H, 0x1234) > 500);
    // Radar-lost banner occupies the top centre.
    ASSERT_TRUE(fb[10 * W + W / 2] != 0x1234);

    // Contacts at extreme positions on a tiny frame must clip, not overflow.
    airsoft_overlay_t overlay = {0};
    overlay.count = 2;
    overlay.blips[0] = (airsoft_overlay_blip_t){
        .x = 0, .y = 0, .range_m = 1.0f, .range_valid = true, .valid = true,
        .source_flags = AIRSOFT_TRACK_SOURCE_RADAR | AIRSOFT_TRACK_SOURCE_CAMERA,
        .box_width = 400, .box_height = 400, .track_id = 9};
    overlay.blips[1] = (airsoft_overlay_blip_t){
        .x = 30, .y = 20, .offscreen = true, .valid = true,
        .source_flags = AIRSOFT_TRACK_SOURCE_RADAR, .track_id = 1};
    overlay_draw_contacts(fb, 32, 24, &overlay, 8.0f);
    overlay_draw_hud(fb, 32, 24, &hud);

    for (int i = 0; i < GUARD; ++i) {
        ASSERT_TRUE(mem[i] == 0x1234);
        ASSERT_TRUE(mem[GUARD + W * H + i] == 0x1234);
    }
    free(mem);
}

static void test_text_width(void) {
    ASSERT_TRUE(overlay_text_width("", 2) == 0);
    ASSERT_TRUE(overlay_text_width("A", 1) == 3);
    ASSERT_TRUE(overlay_text_width("NO RADAR", 2) == 8 * 8 - 2);
    ASSERT_TRUE(overlay_text_width(NULL, 1) == 0);
}

static void test_perspective_silhouette_geometry(void) {
    airsoft_overlay_t overlay;
    airsoft_track_frame_t tracks = one_track(0.0f, AIRSOFT_TRACK_SOURCE_RADAR);
    tracks.tracks[0].y_m = 4.0f;
    tracks.tracks[0].velocity_y_mps = -1.0f;  // walking straight at the scope
    radar_overlay_project_camera(&tracks, W, H, 66.0f, 1.5f, &overlay);
    ASSERT_TRUE(overlay.count == 1);
    const airsoft_overlay_blip_t *b = &overlay.blips[0];
    ASSERT_TRUE(b->perspective);
    // f = 160 / tan(33 deg) = 246.4 px; at 4 m that is 61.6 px per metre.
    // Feet 1.5 m below the optical axis, head 0.25 m above it.
    const float ppm = (160.0f / tanf(33.0f * 3.14159265f / 180.0f)) / 4.0f;
    ASSERT_NEAR((float)b->box_height, 1.75f * ppm, 1.0f);
    ASSERT_NEAR((float)b->box_width, 0.5f * ppm, 1.0f);
    const float feet = 120.0f + 1.5f * ppm;
    const float head = 120.0f - 0.25f * ppm;
    ASSERT_NEAR((float)b->box_cy, 0.5f * (feet + head), 1.0f);
    ASSERT_NEAR((float)b->y, 120.0f + 0.2f * ppm, 1.0f);  // chest marker
    ASSERT_NEAR((float)b->x, 160.0f, 1.0f);
    ASSERT_NEAR(b->closing_mps, 1.0f, 0.01f);

    // Twice as far: half the size, closer to the horizon.
    tracks.tracks[0].range_m = 8.0f;
    tracks.tracks[0].y_m = 8.0f;
    tracks.tracks[0].velocity_y_mps = 1.0f;  // walking away
    radar_overlay_project_camera(&tracks, W, H, 66.0f, 1.5f, &overlay);
    ASSERT_NEAR((float)overlay.blips[0].box_height, 1.75f * ppm / 2.0f, 1.0f);
    ASSERT_TRUE(overlay.blips[0].closing_mps < 0.0f);

    // Camera-only tracks keep their detected image box.
    tracks.tracks[0].range_valid = false;
    tracks.tracks[0].image_y = 90;
    tracks.tracks[0].image_width = 30;
    tracks.tracks[0].image_height = 70;
    radar_overlay_project_camera(&tracks, W, H, 66.0f, 1.5f, &overlay);
    ASSERT_TRUE(!overlay.blips[0].perspective);
    ASSERT_TRUE(overlay.blips[0].y == 90 && overlay.blips[0].box_height == 70);

    // A contact at the muzzle must not overflow the box size.
    tracks.tracks[0].range_valid = true;
    tracks.tracks[0].range_m = 0.01f;
    radar_overlay_project_camera(&tracks, W, H, 66.0f, 1.5f, &overlay);
    ASSERT_TRUE(overlay.blips[0].box_height > 0 && overlay.blips[0].box_height < 2000);
}

static void test_hidden_count(void) {
    airsoft_track_frame_t tracks = {0};
    const uint8_t flags[4] = {
        AIRSOFT_TRACK_SOURCE_RADAR,                                 // behind cover
        AIRSOFT_TRACK_SOURCE_RADAR | AIRSOFT_TRACK_SOURCE_CAMERA,   // visible
        AIRSOFT_TRACK_SOURCE_CAMERA,                                // camera only
        AIRSOFT_TRACK_SOURCE_RADAR,                                 // off to the side
    };
    tracks.count = 4;
    for (int i = 0; i < 4; ++i) {
        const airsoft_track_frame_t single = one_track(i == 3 ? 50.0f : 0.0f, flags[i]);
        tracks.tracks[i] = single.tracks[0];
    }
    airsoft_overlay_t overlay;
    radar_overlay_project_camera(&tracks, W, H, 66.0f, 1.5f, &overlay);
    ASSERT_TRUE(radar_overlay_count_hidden(&overlay) == 1);
    ASSERT_TRUE(radar_overlay_count_hidden(NULL) == 0);
}

static void test_new_views_stay_in_bounds(void) {
    enum { GUARD = 512 };
    uint16_t *mem = malloc(sizeof(uint16_t) * (W * H + 2 * GUARD));
    ASSERT_TRUE(mem != NULL);
    for (int i = 0; i < W * H + 2 * GUARD; ++i) mem[i] = 0x1234;
    uint16_t *fb = mem + GUARD;

    // Silhouettes: near (huge box), far, memory and predicted ghosts, edge.
    airsoft_track_frame_t tracks = {0};
    const float ranges[5] = {0.4f, 3.0f, 7.5f, 5.0f, 4.0f};
    const float bearings[5] = {0.0f, -20.0f, 25.0f, 5.0f, 70.0f};
    const uint8_t flags[5] = {
        AIRSOFT_TRACK_SOURCE_RADAR,
        AIRSOFT_TRACK_SOURCE_RADAR | AIRSOFT_TRACK_SOURCE_CAMERA,
        AIRSOFT_TRACK_SOURCE_MEMORY,
        AIRSOFT_TRACK_SOURCE_PREDICTED,
        AIRSOFT_TRACK_SOURCE_RADAR,
    };
    tracks.count = 5;
    for (int i = 0; i < 5; ++i) {
        const airsoft_track_frame_t single = one_track(bearings[i], flags[i]);
        tracks.tracks[i] = single.tracks[0];
        tracks.tracks[i].id = (uint8_t)(i + 1);
        tracks.tracks[i].range_m = ranges[i];
        tracks.tracks[i].x_m = sinf(bearings[i] * 3.14159265f / 180.0f) * ranges[i];
        tracks.tracks[i].y_m = cosf(bearings[i] * 3.14159265f / 180.0f) * ranges[i];
        tracks.tracks[i].velocity_y_mps = -1.5f;
        tracks.tracks[i].unseen_ms = 3200;
    }
    airsoft_overlay_t overlay;
    radar_overlay_project_camera(&tracks, W, H, 66.0f, 1.5f, &overlay);
    overlay_draw_contacts(fb, W, H, &overlay, 8.0f);
    ASSERT_TRUE(count_changed(fb, W * H, 0x1234) > 300);

    // Plan view and range scale, including a tiny frame.
    overlay_draw_plan(fb, W, H, &tracks, 8.0f, 45.0f, 66.0f);
    overlay_draw_range_scale(fb, W, H, 8.0f);
    overlay_draw_plan(fb, 24, 18, &tracks, 8.0f, 45.0f, 66.0f);
    overlay_draw_contacts(fb, 24, 18, &overlay, 8.0f);
    overlay_draw_plan(fb, W, H, NULL, 8.0f, 45.0f, 66.0f);

    scope_hud_t hud = {.hidden_count = 3, .plan_view = true, .declutter = true};
    overlay_draw_hud(fb, W, H, &hud);

    for (int i = 0; i < GUARD; ++i) {
        ASSERT_TRUE(mem[i] == 0x1234);
        ASSERT_TRUE(mem[GUARD + W * H + i] == 0x1234);
    }
    free(mem);
}

int main(void) {
    test_camera_model_round_trip();
    test_off_axis_projection_is_rectilinear();
    test_declutter_keeps_live_radar_contacts();
    test_hud_draws_and_stays_in_bounds();
    test_text_width();
    test_perspective_silhouette_geometry();
    test_hidden_count();
    test_new_views_stay_in_bounds();
    puts("overlay tests passed");
    return EXIT_SUCCESS;
}
