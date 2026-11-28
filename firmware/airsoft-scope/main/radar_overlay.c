#include <math.h>
#include <string.h>

#include "camera_model.h"
#include "radar_overlay.h"

static float clampf(float value, float min_value, float max_value) {
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static int16_t to_px(float value) {
    return (int16_t)lroundf(clampf(value, -30000.0f, 30000.0f));
}

// Fields shared by both projections: bearing -> x, identity and kinematics.
static void project_common(
    const airsoft_track_t *track,
    int width,
    float camera_hfov_deg,
    airsoft_overlay_blip_t *blip) {
    float projected_x = 0.0f;
    const bool projectable = camera_model_bearing_to_x(
        track->bearing_deg, width, camera_hfov_deg, &projected_x);
    blip->offscreen = !projectable || projected_x < 0.0f || projected_x >= (float)width;
    blip->x = (int16_t)lroundf(clampf(projected_x, 7.0f, (float)width - 8.0f));
    blip->bearing_deg = track->bearing_deg;
    blip->range_m = track->range_m;
    blip->confidence = track->confidence;
    blip->track_id = track->id;
    blip->source_flags = track->source_flags;
    blip->range_valid = track->range_valid;
    blip->unseen_ms = track->unseen_ms;
    if (track->range_valid && track->range_m > 0.2f) {
        // Radial speed toward the scope: minus the velocity's component along
        // the line of sight.
        blip->closing_mps = -(track->x_m * track->velocity_x_mps +
                              track->y_m * track->velocity_y_mps) / track->range_m;
    }
    blip->valid = true;
}

static void camera_only_box(const airsoft_track_t *track, int height,
                            airsoft_overlay_blip_t *blip) {
    blip->y = (int16_t)lroundf(clampf((float)track->image_y, 7.0f, (float)height - 8.0f));
    blip->box_cy = blip->y;
    blip->box_width = track->image_width;
    blip->box_height = track->image_height;
}

void radar_overlay_project(
    const airsoft_track_frame_t *frame,
    int display_width,
    int display_height,
    float camera_hfov_deg,
    float max_range_m,
    airsoft_overlay_t *overlay) {
    if (!overlay) {
        return;
    }
    memset(overlay, 0, sizeof(*overlay));

    if (!frame || display_width <= 0 || display_height <= 0 ||
        camera_hfov_deg <= 0.0f || max_range_m <= 0.0f) {
        return;
    }

    for (uint8_t i = 0; i < frame->count && overlay->count < AIRSOFT_MAX_TARGETS; ++i) {
        const airsoft_track_t *track = &frame->tracks[i];
        if (!track->valid) {
            continue;
        }
        airsoft_overlay_blip_t *blip = &overlay->blips[overlay->count++];
        project_common(track, display_width, camera_hfov_deg, blip);
        if (track->range_valid) {
            blip->y = (int16_t)lroundf(
                (float)display_height *
                (1.0f - clampf(track->range_m / max_range_m, 0.0f, 1.0f)));
            blip->box_cy = blip->y;
            blip->box_width = track->image_width;
            blip->box_height = track->image_height;
        } else {
            camera_only_box(track, display_height, blip);
        }
    }
}

void radar_overlay_project_camera(
    const airsoft_track_frame_t *frame,
    int display_width,
    int display_height,
    float camera_hfov_deg,
    float camera_height_m,
    airsoft_overlay_t *overlay) {
    if (!overlay) {
        return;
    }
    memset(overlay, 0, sizeof(*overlay));
    if (!frame || display_width <= 0 || display_height <= 0 || camera_hfov_deg <= 0.0f) {
        return;
    }

    const float focal = camera_model_focal_px(display_width, camera_hfov_deg);
    const float horizon = 0.5f * (float)display_height;  // scope held level
    for (uint8_t i = 0; i < frame->count && overlay->count < AIRSOFT_MAX_TARGETS; ++i) {
        const airsoft_track_t *track = &frame->tracks[i];
        if (!track->valid) {
            continue;
        }
        airsoft_overlay_blip_t *blip = &overlay->blips[overlay->count++];
        project_common(track, display_width, camera_hfov_deg, blip);
        if (!track->range_valid) {
            camera_only_box(track, display_height, blip);
            continue;
        }
        // Depth along the optical axis, as the pinhole model needs. Clamp so
        // a contact right at the muzzle cannot blow up the box size.
        const float depth = fmaxf(
            track->range_m * cosf(track->bearing_deg * CAMERA_MODEL_DEG_TO_RAD), 0.3f);
        const float px_per_m = focal / depth;
        const float feet = horizon + camera_height_m * px_per_m;
        const float head = horizon - (AIRSOFT_PERSON_HEIGHT_M - camera_height_m) * px_per_m;
        blip->perspective = true;
        blip->box_width = to_px(AIRSOFT_PERSON_WIDTH_M * px_per_m);
        blip->box_height = to_px(feet - head);
        blip->box_cy = to_px(0.5f * (feet + head));
        const float chest = horizon + (camera_height_m - AIRSOFT_PERSON_CHEST_M) * px_per_m;
        blip->y = (int16_t)lroundf(clampf(chest, 7.0f, (float)display_height - 8.0f));
    }
}

void radar_overlay_declutter(airsoft_overlay_t *overlay) {
    if (!overlay) {
        return;
    }
    uint8_t kept = 0;
    for (uint8_t i = 0; i < overlay->count; ++i) {
        const airsoft_overlay_blip_t *blip = &overlay->blips[i];
        const bool radar_backed = (blip->source_flags & AIRSOFT_TRACK_SOURCE_RADAR) != 0;
        const bool stale = (blip->source_flags &
            (AIRSOFT_TRACK_SOURCE_PREDICTED | AIRSOFT_TRACK_SOURCE_MEMORY)) != 0;
        if (blip->valid && radar_backed && !stale) {
            overlay->blips[kept++] = *blip;
        }
    }
    for (uint8_t i = kept; i < overlay->count; ++i) {
        memset(&overlay->blips[i], 0, sizeof(overlay->blips[i]));
    }
    overlay->count = kept;
}

uint8_t radar_overlay_count_hidden(const airsoft_overlay_t *overlay) {
    if (!overlay) {
        return 0;
    }
    uint8_t hidden = 0;
    for (uint8_t i = 0; i < overlay->count; ++i) {
        const airsoft_overlay_blip_t *blip = &overlay->blips[i];
        const bool radar = (blip->source_flags & AIRSOFT_TRACK_SOURCE_RADAR) != 0;
        const bool camera = (blip->source_flags & AIRSOFT_TRACK_SOURCE_CAMERA) != 0;
        if (blip->valid && radar && !camera && !blip->offscreen) {
            ++hidden;
        }
    }
    return hidden;
}
