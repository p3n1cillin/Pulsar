#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "overlay_draw.h"

#define OVERLAY_PI 3.14159265358979323846f

uint16_t overlay_rgb565(uint8_t r, uint8_t g, uint8_t b) {
    // ST7789 over SPI expects big-endian 16-bit pixels; byte-swap so the
    // little-endian framebuffer is read back in the right order.
    const uint16_t v = (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
    return (uint16_t)((v >> 8) | (v << 8));
}

static bool in_bounds(int x, int y, int width, int height) {
    return x >= 0 && y >= 0 && x < width && y < height;
}

static void put_pixel(uint16_t *fb, int width, int height, int x, int y, uint16_t color) {
    if (in_bounds(x, y, width, height)) {
        fb[(size_t)y * (size_t)width + (size_t)x] = color;
    }
}

static void draw_disk(uint16_t *fb, int width, int height, int cx, int cy, int radius, uint16_t color) {
    for (int y = -radius; y <= radius; ++y) {
        for (int x = -radius; x <= radius; ++x) {
            if ((x * x + y * y) <= radius * radius) {
                put_pixel(fb, width, height, cx + x, cy + y, color);
            }
        }
    }
}

static void draw_ring(uint16_t *fb, int width, int height, int cx, int cy, int radius, uint16_t color) {
    for (int angle = 0; angle < 360; ++angle) {
        const float rad = (float)angle * OVERLAY_PI / 180.0f;
        const int x = cx + (int)lroundf(cosf(rad) * (float)radius);
        const int y = cy + (int)lroundf(sinf(rad) * (float)radius);
        put_pixel(fb, width, height, x, y, color);
        put_pixel(fb, width, height, x + 1, y, color);
    }
}

static void draw_dashed_ring(
    uint16_t *fb,
    int width,
    int height,
    int cx,
    int cy,
    int radius,
    uint16_t color) {
    for (int angle = 0; angle < 360; angle += 3) {
        if ((angle / 18) % 2 != 0) continue;
        const float rad = (float)angle * OVERLAY_PI / 180.0f;
        const int x = cx + (int)lroundf(cosf(rad) * (float)radius);
        const int y = cy + (int)lroundf(sinf(rad) * (float)radius);
        put_pixel(fb, width, height, x, y, color);
    }
}

static void draw_box_corners(
    uint16_t *fb,
    int width,
    int height,
    int cx,
    int cy,
    int box_width,
    int box_height,
    uint16_t color) {
    const int half_w = box_width > 10 ? box_width / 2 : 8;
    const int half_h = box_height > 10 ? box_height / 2 : 12;
    const int arm = 5;
    for (int i = 0; i < arm; ++i) {
        put_pixel(fb, width, height, cx - half_w + i, cy - half_h, color);
        put_pixel(fb, width, height, cx - half_w, cy - half_h + i, color);
        put_pixel(fb, width, height, cx + half_w - i, cy - half_h, color);
        put_pixel(fb, width, height, cx + half_w, cy - half_h + i, color);
        put_pixel(fb, width, height, cx - half_w + i, cy + half_h, color);
        put_pixel(fb, width, height, cx - half_w, cy + half_h - i, color);
        put_pixel(fb, width, height, cx + half_w - i, cy + half_h, color);
        put_pixel(fb, width, height, cx + half_w, cy + half_h - i, color);
    }
}

// 3x5 font, one row per byte (bit 2 = left column). Digits, A-Z and a few
// symbols are enough for track IDs and the status HUD.
static const char font_chars[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ+-.%:/";
static const uint8_t font_glyphs[][5] = {
    {7, 5, 5, 5, 7}, {2, 6, 2, 2, 7}, {7, 1, 7, 4, 7}, {7, 1, 7, 1, 7},  // 0-3
    {5, 5, 7, 1, 1}, {7, 4, 7, 1, 7}, {7, 4, 7, 5, 7}, {7, 1, 1, 1, 1},  // 4-7
    {7, 5, 7, 5, 7}, {7, 5, 7, 1, 7},                                    // 8-9
    {2, 5, 7, 5, 5}, {6, 5, 6, 5, 6}, {3, 4, 4, 4, 3}, {6, 5, 5, 5, 6},  // A-D
    {7, 4, 6, 4, 7}, {7, 4, 6, 4, 4}, {3, 4, 5, 5, 3}, {5, 5, 7, 5, 5},  // E-H
    {7, 2, 2, 2, 7}, {1, 1, 1, 5, 2}, {5, 5, 6, 5, 5}, {4, 4, 4, 4, 7},  // I-L
    {5, 7, 7, 5, 5}, {6, 5, 5, 5, 5}, {2, 5, 5, 5, 2}, {6, 5, 6, 4, 4},  // M-P
    {2, 5, 5, 6, 3}, {6, 5, 6, 5, 5}, {3, 4, 2, 1, 6}, {7, 2, 2, 2, 2},  // Q-T
    {5, 5, 5, 5, 7}, {5, 5, 5, 5, 2}, {5, 5, 7, 7, 5}, {5, 5, 2, 5, 5},  // U-X
    {5, 5, 2, 2, 2}, {7, 1, 2, 4, 7},                                    // Y-Z
    {0, 2, 7, 2, 0}, {0, 0, 7, 0, 0}, {0, 0, 0, 0, 2}, {5, 1, 2, 4, 5},  // + - . %
    {0, 2, 0, 2, 0}, {1, 1, 2, 4, 4},                                    // : /
};

static const uint8_t *glyph_for(char c) {
    if (c >= 'a' && c <= 'z') {
        c = (char)(c - 'a' + 'A');
    }
    const char *hit = c ? strchr(font_chars, c) : NULL;
    return hit ? font_glyphs[hit - font_chars] : NULL;
}

static void fill_rect(
    uint16_t *fb, int width, int height, int x, int y, int w, int h, uint16_t color) {
    for (int yy = y; yy < y + h; ++yy) {
        for (int xx = x; xx < x + w; ++xx) {
            put_pixel(fb, width, height, xx, yy, color);
        }
    }
}

int overlay_text_width(const char *text, int scale) {
    if (!text || scale < 1) {
        return 0;
    }
    const int n = (int)strlen(text);
    return n > 0 ? n * 4 * scale - scale : 0;
}

int overlay_draw_text(
    uint16_t *fb,
    int width,
    int height,
    int x,
    int y,
    const char *text,
    int scale,
    uint16_t color) {
    if (!fb || !text || scale < 1) {
        return 0;
    }
    int cursor = x;
    for (const char *c = text; *c; ++c) {
        const uint8_t *glyph = glyph_for(*c);
        if (glyph) {
            for (int row = 0; row < 5; ++row) {
                for (int col = 0; col < 3; ++col) {
                    if (glyph[row] & (1U << (2 - col))) {
                        fill_rect(fb, width, height, cursor + col * scale, y + row * scale,
                                  scale, scale, color);
                    }
                }
            }
        }
        cursor += 4 * scale;
    }
    return overlay_text_width(text, scale);
}

static void draw_digit(
    uint16_t *fb,
    int width,
    int height,
    int x,
    int y,
    uint8_t digit,
    uint16_t color) {
    const char text[2] = {(char)('0' + digit % 10), '\0'};
    overlay_draw_text(fb, width, height, x, y, text, 1, color);
}

static void draw_edge_chevron(
    uint16_t *fb,
    int width,
    int height,
    int x,
    int y,
    uint16_t color) {
    const int direction = x < width / 2 ? 1 : -1;
    for (int i = 0; i < 7; ++i) {
        put_pixel(fb, width, height, x + direction * i, y - i, color);
        put_pixel(fb, width, height, x + direction * i, y + i, color);
    }
}

static void draw_crosshair(
    uint16_t *fb,
    int width,
    int height,
    int cx,
    int cy,
    int arm,
    uint16_t color) {
    for (int i = -arm; i <= arm; ++i) {
        put_pixel(fb, width, height, cx + i, cy, color);
        put_pixel(fb, width, height, cx, cy + i, color);
    }
}

static int marker_radius(float range_m, float max_range_m, bool range_valid) {
    if (!range_valid) {
        return 9;
    }
    const float normalized = range_m / max_range_m;
    const float scaled = 14.0f - normalized * 8.0f;
    if (scaled < 6.0f) {
        return 6;
    }
    if (scaled > 14.0f) {
        return 14;
    }
    return (int)lroundf(scaled);
}

static void draw_text_outlined(
    uint16_t *fb, int width, int height, int x, int y, const char *text, int scale,
    uint16_t color);

static void draw_line(
    uint16_t *fb, int width, int height, int x0, int y0, int x1, int y1, uint16_t color,
    int dash) {
    // Bresenham; dash > 0 draws `dash` pixels on, `dash` off.
    const int dx = abs(x1 - x0);
    const int dy = -abs(y1 - y0);
    const int sx = x0 < x1 ? 1 : -1;
    const int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    int n = 0;
    // Bound the walk so huge off-screen coordinates cannot stall the frame.
    for (int guard = 0; guard < 4096; ++guard) {
        if (dash <= 0 || (n / dash) % 2 == 0) {
            put_pixel(fb, width, height, x0, y0, color);
        }
        ++n;
        if (x0 == x1 && y0 == y1) {
            break;
        }
        const int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

static int clamp_i(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static void draw_rect_outline(
    uint16_t *fb, int width, int height, int x0, int y0, int x1, int y1, uint16_t color,
    int dash) {
    // Clip to a margin around the screen first so lines stay short.
    x0 = clamp_i(x0, -4, width + 4);
    x1 = clamp_i(x1, -4, width + 4);
    y0 = clamp_i(y0, -4, height + 4);
    y1 = clamp_i(y1, -4, height + 4);
    draw_line(fb, width, height, x0, y0, x1, y0, color, dash);
    draw_line(fb, width, height, x1, y0, x1, y1, color, dash);
    draw_line(fb, width, height, x1, y1, x0, y1, color, dash);
    draw_line(fb, width, height, x0, y1, x0, y0, color, dash);
}

// Alpha-blend two wire-order (big-endian) RGB565 pixels; alpha 0..256.
static uint16_t blend565(uint16_t dst_wire, uint16_t src_wire, int alpha) {
    const uint16_t d = (uint16_t)((dst_wire >> 8) | (dst_wire << 8));
    const uint16_t s = (uint16_t)((src_wire >> 8) | (src_wire << 8));
    const int inv = 256 - alpha;
    const int r = (((s >> 11) & 0x1F) * alpha + ((d >> 11) & 0x1F) * inv) >> 8;
    const int g = (((s >> 5) & 0x3F) * alpha + ((d >> 5) & 0x3F) * inv) >> 8;
    const int b = ((s & 0x1F) * alpha + (d & 0x1F) * inv) >> 8;
    const uint16_t v = (uint16_t)((r << 11) | (g << 5) | b);
    return (uint16_t)((v >> 8) | (v << 8));
}

static void tint_pixel(uint16_t *fb, int width, int height, int x, int y, uint16_t color,
                       int alpha) {
    if (in_bounds(x, y, width, height)) {
        uint16_t *px = &fb[(size_t)y * (size_t)width + (size_t)x];
        *px = blend565(*px, color, alpha);
    }
}

// Person outline: head circle over a body box, sized from the projected
// player height so it shrinks with distance like the real person would.
// fill_alpha > 0 tints the shape ("x-ray" look for a player behind cover).
static void draw_silhouette(
    uint16_t *fb, int width, int height, int cx, int cy, int box_w, int box_h,
    uint16_t color, bool dashed, int fill_alpha) {
    if (box_h < 8) {
        box_h = 8;
    }
    if (box_w < 4) {
        box_w = 4;
    }
    const int top = cy - box_h / 2;
    const int bottom = cy + box_h / 2;
    int head_r = box_w * 2 / 9;
    if (head_r < 2) head_r = 2;
    if (head_r > 40) head_r = 40;
    const int head_cy = top + head_r;
    const int body_top = head_cy + head_r + 1;
    const int half = box_w / 2;

    if (fill_alpha > 0) {
        const int y0 = clamp_i(body_top, 0, height);
        const int y1 = clamp_i(bottom, -1, height - 1);
        const int x0 = clamp_i(cx - half, 0, width);
        const int x1 = clamp_i(cx + half, -1, width - 1);
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                tint_pixel(fb, width, height, x, y, color, fill_alpha);
            }
        }
        for (int y = -head_r; y <= head_r; ++y) {
            for (int x = -head_r; x <= head_r; ++x) {
                if (x * x + y * y <= head_r * head_r) {
                    tint_pixel(fb, width, height, cx + x, head_cy + y, color, fill_alpha);
                }
            }
        }
    }

    // Dark keyline first so the outline reads on bright and textured scenes.
    const uint16_t keyline = overlay_rgb565(0, 0, 0);
    const int dash = dashed ? 5 : 0;
    draw_rect_outline(fb, width, height, cx - half - 1, body_top - 1, cx + half + 1,
                      bottom + 1, keyline, dash);
    draw_rect_outline(fb, width, height, cx - half, body_top, cx + half, bottom, color, dash);
    draw_rect_outline(fb, width, height, cx - half + 1, body_top + 1, cx + half - 1,
                      bottom - 1, color, dash);
    if (dashed) {
        draw_dashed_ring(fb, width, height, cx, head_cy, head_r, color);
        draw_dashed_ring(fb, width, height, cx, head_cy, head_r + 1, color);
    } else {
        draw_ring(fb, width, height, cx, head_cy, head_r, color);
    }
}

static void draw_approach_chevron(uint16_t *fb, int width, int height, int x, int y,
                                  uint16_t color) {
    // Downward double chevron: the contact is closing on the operator.
    for (int k = 0; k < 2; ++k) {
        for (int i = 0; i <= 4; ++i) {
            put_pixel(fb, width, height, x - 4 + i, y + i + k * 4, color);
            put_pixel(fb, width, height, x + 4 - i, y + i + k * 4, color);
        }
    }
}

static void format_range(char *buf, size_t cap, float range_m) {
    if (range_m < 10.0f) {
        snprintf(buf, cap, "%.1fM", (double)range_m);
    } else {
        snprintf(buf, cap, "%dM", (int)lroundf(range_m));
    }
}

#define CLOSING_SHOW_MPS 0.4f
#define LABEL_W 26

// Would a label column at [x0, x0 + LABEL_W) cover another contact's marker
// or silhouette?
static bool label_collides(const airsoft_overlay_t *overlay, uint8_t self, int x0) {
    for (uint8_t j = 0; j < overlay->count; ++j) {
        const airsoft_overlay_blip_t *o = &overlay->blips[j];
        if (j == self || !o->valid || o->offscreen) {
            continue;
        }
        const int half = o->perspective ? o->box_width / 2 + 2 : 10;
        if (x0 < o->x + half && x0 + LABEL_W > o->x - half) {
            return true;
        }
    }
    return false;
}

void overlay_draw_contacts(
    uint16_t *framebuffer,
    int width,
    int height,
    const airsoft_overlay_t *overlay,
    float max_range_m) {
    if (!framebuffer || !overlay) {
        return;
    }

    const uint16_t radar_outer = overlay_rgb565(255, 120, 0);
    const uint16_t radar_inner = overlay_rgb565(255, 220, 64);
    const uint16_t camera_color = overlay_rgb565(30, 220, 255);
    const uint16_t fused_outer = overlay_rgb565(255, 48, 32);
    const uint16_t predicted_color = overlay_rgb565(155, 125, 70);
    const uint16_t memory_color = overlay_rgb565(150, 150, 160);
    const uint16_t contact_core = overlay_rgb565(255, 255, 255);

    for (uint8_t i = 0; i < overlay->count; ++i) {
        const airsoft_overlay_blip_t *blip = &overlay->blips[i];
        if (!blip->valid) {
            continue;
        }

        const int cx = blip->x;
        const int cy = blip->y;
        const bool radar = (blip->source_flags & AIRSOFT_TRACK_SOURCE_RADAR) != 0;
        const bool camera = (blip->source_flags & AIRSOFT_TRACK_SOURCE_CAMERA) != 0;
        const bool predicted = (blip->source_flags & AIRSOFT_TRACK_SOURCE_PREDICTED) != 0;
        const bool memory = (blip->source_flags & AIRSOFT_TRACK_SOURCE_MEMORY) != 0;
        const bool stale = predicted || memory;
        const uint16_t stale_color = memory ? memory_color : predicted_color;
        const uint16_t main_color = stale ? stale_color
            : (radar && camera) ? fused_outer
            : radar ? radar_outer
            : camera_color;
        char range_label[16] = {0};
        if (blip->range_valid) {
            format_range(range_label, sizeof(range_label), blip->range_m);
        }

        if (blip->offscreen) {
            draw_edge_chevron(framebuffer, width, height, cx, cy, main_color);
            const int tx = cx < width / 2 ? cx + 9 : cx - 12;
            draw_digit(framebuffer, width, height, tx, cy - 2, blip->track_id, main_color);
            if (range_label[0]) {
                const int lw = overlay_text_width(range_label, 1);
                draw_text_outlined(framebuffer, width, height,
                                   cx < width / 2 ? cx + 9 : cx - 4 - lw, cy + 6,
                                   range_label, 1, main_color);
            }
            continue;
        }

        int label_dx;
        if (blip->perspective) {
            // Radar contact drawn as a person at its real position. Dashed =
            // the camera cannot see them (behind cover) or the fix is old.
            const bool dashed = stale || !camera;
            // Fill a hidden player so they stand out through the wall; leave
            // a camera-visible player unobscured.
            const int fill = stale ? 48 : (camera ? 0 : 96);
            draw_silhouette(framebuffer, width, height, cx, blip->box_cy, blip->box_width,
                            blip->box_height, main_color, dashed, fill);
            if (!stale) {
                draw_crosshair(framebuffer, width, height, cx, cy, 5, main_color);
                draw_disk(framebuffer, width, height, cx, cy, 2, contact_core);
            } else {
                draw_ring(framebuffer, width, height, cx, cy, 3, stale_color);
            }
            label_dx = blip->box_width / 2 + 5;
            if (label_dx < 9) label_dx = 9;
        } else {
            const int radius = marker_radius(blip->range_m, max_range_m, blip->range_valid);
            if (stale) {
                draw_dashed_ring(framebuffer, width, height, cx, cy, radius + 3, stale_color);
            } else if (radar) {
                const uint16_t outer = camera ? fused_outer : radar_outer;
                draw_ring(framebuffer, width, height, cx, cy, radius + 4, outer);
                draw_ring(framebuffer, width, height, cx, cy, radius + 2, outer);
                draw_disk(framebuffer, width, height, cx, cy, radius - 2, radar_inner);
            } else if (camera) {
                draw_ring(framebuffer, width, height, cx, cy, radius, camera_color);
            }
            if (camera && !stale) {
                draw_box_corners(framebuffer, width, height, cx, blip->box_cy,
                                 blip->box_width, blip->box_height, camera_color);
            }
            if (!stale) {
                draw_disk(framebuffer, width, height, cx, cy, 2, contact_core);
                draw_crosshair(framebuffer, width, height, cx, cy, radius + 6, main_color);
            }
            label_dx = radius + 7;
        }

        // Labels: track id, range, age of a last-known fix, closing cue.
        const int right_x = cx + label_dx;
        const int left_x = cx - label_dx - LABEL_W + 2;
        bool label_left = right_x + LABEL_W > width;
        if (!label_left && label_collides(overlay, i, right_x) && left_x >= 0 &&
            !label_collides(overlay, i, left_x)) {
            label_left = true;
        }
        const int lx = label_left ? left_x : right_x;
        draw_digit(framebuffer, width, height, lx, cy - 2, blip->track_id,
                   stale ? stale_color : contact_core);
        int ly = cy + 6;
        if (range_label[0]) {
            draw_text_outlined(framebuffer, width, height, lx, ly, range_label, 1,
                               stale ? stale_color : contact_core);
            ly += 8;
        }
        if (memory) {
            char age[12];
            snprintf(age, sizeof(age), "%uS", (unsigned)((blip->unseen_ms + 500U) / 1000U));
            draw_text_outlined(framebuffer, width, height, lx, ly, age, 1, memory_color);
        } else if (!stale && radar && blip->closing_mps > CLOSING_SHOW_MPS) {
            draw_approach_chevron(framebuffer, width, height, lx + 4, ly, fused_outer);
        }
    }
}

void overlay_draw_range_scale(
    uint16_t *framebuffer, int width, int height, float max_range_m) {
    if (!framebuffer || width <= 0 || height <= 0 || max_range_m <= 0.0f) {
        return;
    }
    // Matches radar_overlay_project's range layout: near = bottom.
    const uint16_t tick = overlay_rgb565(120, 200, 160);
    const int step = max_range_m > 8.0f ? 4 : 2;
    for (int r = step; r < (int)max_range_m; r += step) {
        const int y = (int)lroundf((float)height * (1.0f - (float)r / max_range_m));
        for (int x = 0; x < 6; ++x) {
            put_pixel(framebuffer, width, height, x, y, tick);
        }
        char label[8];
        snprintf(label, sizeof(label), "%dM", r);
        draw_text_outlined(framebuffer, width, height, 8, y - 2, label, 1, tick);
    }
}

void overlay_draw_plan(
    uint16_t *framebuffer,
    int width,
    int height,
    const airsoft_track_frame_t *tracks,
    float max_range_m,
    float radar_half_fov_deg,
    float camera_hfov_deg) {
    if (!framebuffer || width <= 0 || height <= 0 || max_range_m <= 0.0f) {
        return;
    }
    const uint16_t bg = overlay_rgb565(4, 10, 14);
    const uint16_t ring = overlay_rgb565(0, 70, 50);
    const uint16_t ring_label = overlay_rgb565(90, 170, 130);
    const uint16_t fov_edge = overlay_rgb565(0, 120, 80);
    const uint16_t cam_edge = overlay_rgb565(40, 90, 120);
    const uint16_t radar_color = overlay_rgb565(255, 120, 0);
    const uint16_t fused_color = overlay_rgb565(255, 48, 32);
    const uint16_t camera_color = overlay_rgb565(30, 220, 255);
    const uint16_t stale_color = overlay_rgb565(150, 150, 160);
    const uint16_t white = overlay_rgb565(255, 255, 255);

    for (size_t i = 0; i < (size_t)width * (size_t)height; ++i) {
        framebuffer[i] = bg;
    }
    // Operator at bottom centre, looking up the screen.
    const int ox = width / 2;
    const int oy = height - 6;
    const float scale = (float)(height - 16) / max_range_m;  // px per metre
    const float deg = OVERLAY_PI / 180.0f;

    // Range arcs every 2 m across the radar's field of view.
    const int step = max_range_m > 8.0f ? 4 : 2;
    for (int r = step; r <= (int)max_range_m; r += step) {
        const float rp = (float)r * scale;
        for (float a = -radar_half_fov_deg; a <= radar_half_fov_deg; a += 0.5f) {
            const int x = ox + (int)lroundf(sinf(a * deg) * rp);
            const int y = oy - (int)lroundf(cosf(a * deg) * rp);
            put_pixel(framebuffer, width, height, x, y, ring);
        }
        char label[8];
        snprintf(label, sizeof(label), "%dM", r);
        const int lx = ox + (int)lroundf(sinf(radar_half_fov_deg * deg) * rp) + 3;
        const int ly = oy - (int)lroundf(cosf(radar_half_fov_deg * deg) * rp) - 2;
        overlay_draw_text(framebuffer, width, height, lx, ly, label, 1, ring_label);
    }
    // Radar coverage edges (solid) and camera field of view (dashed).
    const float far = max_range_m * scale;
    for (int s = -1; s <= 1; s += 2) {
        const float a = (float)s * radar_half_fov_deg * deg;
        draw_line(framebuffer, width, height, ox, oy, ox + (int)lroundf(sinf(a) * far),
                  oy - (int)lroundf(cosf(a) * far), fov_edge, 0);
        const float c = (float)s * 0.5f * camera_hfov_deg * deg;
        draw_line(framebuffer, width, height, ox, oy, ox + (int)lroundf(sinf(c) * far),
                  oy - (int)lroundf(cosf(c) * far), cam_edge, 3);
    }
    draw_disk(framebuffer, width, height, ox, oy, 3, white);

    if (!tracks) {
        return;
    }
    for (uint8_t i = 0; i < tracks->count && i < AIRSOFT_MAX_TRACKS; ++i) {
        const airsoft_track_t *t = &tracks->tracks[i];
        if (!t->valid) {
            continue;
        }
        const bool radar = (t->source_flags & AIRSOFT_TRACK_SOURCE_RADAR) != 0;
        const bool camera = (t->source_flags & AIRSOFT_TRACK_SOURCE_CAMERA) != 0;
        const bool stale = (t->source_flags &
            (AIRSOFT_TRACK_SOURCE_PREDICTED | AIRSOFT_TRACK_SOURCE_MEMORY)) != 0;
        const uint16_t color = stale ? stale_color
            : (radar && camera) ? fused_color
            : radar ? radar_color
            : camera_color;
        if (!t->range_valid) {
            // Camera-only: bearing known, range unknown -> a ray.
            const float a = t->bearing_deg * deg;
            draw_line(framebuffer, width, height, ox, oy, ox + (int)lroundf(sinf(a) * far),
                      oy - (int)lroundf(cosf(a) * far), color, 2);
            continue;
        }
        const int px = ox + (int)lroundf(t->x_m * scale);
        const int py = oy - (int)lroundf(t->y_m * scale);
        if (stale) {
            draw_dashed_ring(framebuffer, width, height, px, py, 6, color);
        } else {
            draw_disk(framebuffer, width, height, px, py, 4, color);
            draw_ring(framebuffer, width, height, px, py, 7, color);
            // One-second motion lead.
            draw_line(framebuffer, width, height, px, py,
                      px + (int)lroundf(t->velocity_x_mps * scale),
                      py - (int)lroundf(t->velocity_y_mps * scale), white, 0);
        }
        char label[24];
        snprintf(label, sizeof(label), "%u %.1fM", (unsigned)(t->id % 10),
                 (double)t->range_m);
        draw_text_outlined(framebuffer, width, height, px + 10, py - 3, label, 1,
                           stale ? stale_color : white);
    }
}

// Text with a 1 px dark outline so it stays readable over a bright camera feed.
static void draw_text_outlined(
    uint16_t *fb, int width, int height, int x, int y, const char *text, int scale,
    uint16_t color) {
    const uint16_t shadow = overlay_rgb565(0, 0, 0);
    static const int offsets[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
    for (int i = 0; i < 4; ++i) {
        overlay_draw_text(fb, width, height, x + offsets[i][0], y + offsets[i][1], text, scale,
                          shadow);
    }
    overlay_draw_text(fb, width, height, x, y, text, scale, color);
}

static void draw_battery(
    uint16_t *fb, int width, int height, uint8_t percent, bool blink_phase) {
    if (percent > 100) {
        percent = 100;
    }
    const bool low = percent <= 15;
    const uint16_t outline = low ? overlay_rgb565(255, 40, 30) : overlay_rgb565(220, 220, 220);
    const uint16_t fill = low ? overlay_rgb565(255, 40, 30)
        : (percent <= 40 ? overlay_rgb565(255, 190, 0) : overlay_rgb565(60, 220, 90));
    const int x = 4;
    const int y = 4;
    const int body_w = 22;
    const int body_h = 10;
    if (low && !blink_phase) {
        return;  // flash the gauge when nearly empty
    }
    for (int i = 0; i < body_w; ++i) {
        put_pixel(fb, width, height, x + i, y, outline);
        put_pixel(fb, width, height, x + i, y + body_h - 1, outline);
    }
    for (int j = 0; j < body_h; ++j) {
        put_pixel(fb, width, height, x, y + j, outline);
        put_pixel(fb, width, height, x + body_w - 1, y + j, outline);
    }
    fill_rect(fb, width, height, x + body_w, y + 3, 2, body_h - 6, outline);
    const int level = ((body_w - 4) * (int)percent + 50) / 100;
    fill_rect(fb, width, height, x + 2, y + 2, level, body_h - 4, fill);

    char label[8];
    snprintf(label, sizeof(label), "%u%%", (unsigned)percent);
    draw_text_outlined(fb, width, height, x + body_w + 5, y + 2, label, 1, outline);
}

static void draw_calibration(
    uint16_t *fb, int width, int height, float boresight_deg) {
    const uint16_t line = overlay_rgb565(80, 255, 120);
    // Dashed boresight reference: centre of the image = camera optical axis.
    for (int y = 22; y < height - 30; ++y) {
        if ((y / 4) % 2 == 0) {
            put_pixel(fb, width, height, width / 2, y, line);
        }
    }
    if (boresight_deg > 99.0f) boresight_deg = 99.0f;
    if (boresight_deg < -99.0f) boresight_deg = -99.0f;
    char label[24];
    snprintf(label, sizeof(label), "CAL %+.1f", (double)boresight_deg);
    const int scale = 2;
    const int text_w = overlay_text_width(label, scale);
    draw_text_outlined(fb, width, height, (width - text_w) / 2, height - 26, label, scale, line);
    const char *hint = "A-  B+  HOLD A SAVE";
    draw_text_outlined(fb, width, height, (width - overlay_text_width(hint, 1)) / 2,
                       height - 10, hint, 1, line);
}

void overlay_draw_hud(
    uint16_t *framebuffer,
    int width,
    int height,
    const scope_hud_t *hud) {
    if (!framebuffer || !hud || width <= 0 || height <= 0) {
        return;
    }

    if (hud->battery_valid) {
        draw_battery(framebuffer, width, height, hud->battery_percent, hud->blink_phase);
    }

    int tag_y = 6;
    if (hud->hidden_count > 0) {
        // The point of the scope: players the radar sees behind cover.
        char tag[20];
        snprintf(tag, sizeof(tag), "%u BEHIND COVER", (unsigned)hud->hidden_count);
        const int scale = 2;
        draw_text_outlined(framebuffer, width, height,
                           width - overlay_text_width(tag, scale) - 5, tag_y, tag, scale,
                           overlay_rgb565(255, 140, 20));
        tag_y += 14;
    }
    if (hud->plan_view || hud->declutter) {
        char tag[12];
        snprintf(tag, sizeof(tag), "%s%s%s", hud->plan_view ? "PLAN" : "",
                 hud->plan_view && hud->declutter ? " " : "", hud->declutter ? "DCL" : "");
        draw_text_outlined(framebuffer, width, height,
                           width - overlay_text_width(tag, 1) - 5, tag_y, tag, 1,
                           overlay_rgb565(255, 120, 0));
    }

    if (hud->radar_lost) {
        // A silent radar must never look like "no one there".
        const uint16_t banner = hud->blink_phase ? overlay_rgb565(200, 20, 20) : overlay_rgb565(110, 0, 0);
        const char *text = "NO RADAR";
        const int scale = 2;
        const int text_w = overlay_text_width(text, scale);
        const int box_w = text_w + 12;
        const int box_x = (width - box_w) / 2;
        fill_rect(framebuffer, width, height, box_x, 3, box_w, 16, banner);
        overlay_draw_text(framebuffer, width, height, box_x + 6, 6, text, scale,
                          overlay_rgb565(255, 255, 255));
    }

    if (hud->calibrating) {
        draw_calibration(framebuffer, width, height, hud->boresight_deg);
    }
}
