// Host preview of the operator display, rendered with the real firmware
// projection and drawing code (radar_overlay.c, overlay_draw.c).
//
//   hud_preview camera <background.rgb565> <out.rgb565>
//   hud_preview plan <out.rgb565>
//
// Frames are 320x240 RGB565 in panel (big-endian) byte order, as the
// firmware's framebuffer holds them. tools/hud_preview.py wraps this and
// converts to PNG. The scene: a wall 3 m out, one player moving behind it,
// one who stopped 3 s ago (last-known marker), one visible in the open.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "overlay_draw.h"
#include "radar_overlay.h"

#define W 320
#define H 240

static airsoft_track_t track(uint8_t id, float x, float y, float vx, float vy, uint8_t flags,
                             uint32_t unseen_ms) {
    airsoft_track_t t = {0};
    t.id = id;
    t.x_m = x;
    t.y_m = y;
    t.velocity_x_mps = vx;
    t.velocity_y_mps = vy;
    t.range_m = hypotf(x, y);
    t.bearing_deg = atan2f(x, y) * 180.0f / 3.14159265f;
    t.source_flags = flags;
    t.confidence = 0.9f;
    t.unseen_ms = unseen_ms;
    t.range_valid = true;
    t.valid = true;
    return t;
}

static airsoft_track_frame_t scene(void) {
    airsoft_track_frame_t f = {0};
    f.tracks[f.count++] = track(1, -0.9f, 4.6f, 0.2f, -1.1f, AIRSOFT_TRACK_SOURCE_RADAR, 0);
    f.tracks[f.count++] = track(2, 1.3f, 5.8f, 0.0f, 0.0f, AIRSOFT_TRACK_SOURCE_MEMORY, 3200);
    f.tracks[f.count++] = track(3, 2.6f, 7.2f, -0.6f, 0.0f,
                                AIRSOFT_TRACK_SOURCE_RADAR | AIRSOFT_TRACK_SOURCE_CAMERA, 0);
    return f;
}

static int write_raw(const char *path, const uint16_t *fb) {
    FILE *f = fopen(path, "wb");
    if (!f) {
        return 1;
    }
    fwrite(fb, sizeof(uint16_t), (size_t)W * H, f);
    fclose(f);
    return 0;
}

int main(int argc, char **argv) {
    static uint16_t fb[W * H];
    const airsoft_track_frame_t tracks = scene();
    if (argc == 4 && strcmp(argv[1], "camera") == 0) {
        FILE *f = fopen(argv[2], "rb");
        if (!f || fread(fb, sizeof(uint16_t), (size_t)W * H, f) != (size_t)W * H) {
            fprintf(stderr, "cannot read %s\n", argv[2]);
            return 1;
        }
        fclose(f);
        airsoft_overlay_t overlay;
        radar_overlay_project_camera(&tracks, W, H, 66.0f, 1.5f, &overlay);
        overlay_draw_contacts(fb, W, H, &overlay, 8.0f);
        const scope_hud_t hud = {
            .hidden_count = radar_overlay_count_hidden(&overlay),
            .battery_valid = true,
            .battery_percent = 72,
        };
        overlay_draw_hud(fb, W, H, &hud);
        return write_raw(argv[3], fb);
    }
    if (argc == 3 && strcmp(argv[1], "plan") == 0) {
        overlay_draw_plan(fb, W, H, &tracks, 8.0f, 45.0f, 66.0f);
        const scope_hud_t hud = {.plan_view = true, .battery_valid = true, .battery_percent = 72,
                                 .hidden_count = 1};
        overlay_draw_hud(fb, W, H, &hud);
        return write_raw(argv[2], fb);
    }
    fprintf(stderr, "usage: hud_preview camera <bg.rgb565> <out.rgb565> | plan <out.rgb565>\n");
    return 2;
}
