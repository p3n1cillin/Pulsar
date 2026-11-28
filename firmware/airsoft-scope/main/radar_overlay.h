#pragma once

#include "scope_types.h"

// Nominal player used to draw a silhouette at a radar contact's true
// position in the camera image.
#define AIRSOFT_PERSON_HEIGHT_M 1.75f
#define AIRSOFT_PERSON_WIDTH_M 0.50f
#define AIRSOFT_PERSON_CHEST_M 1.30f

// Radar-only "scope" layout: x follows bearing (pinhole model), y follows
// range (near = bottom). Used when there is no camera image to match.
void radar_overlay_project(
    const airsoft_track_frame_t *frame,
    int display_width,
    int display_height,
    float camera_hfov_deg,
    float max_range_m,
    airsoft_overlay_t *overlay);

// Camera layout: each radar contact becomes a person-sized silhouette at its
// true position in the image, from range, bearing and the scope's height
// above the ground (scope held level). A player 4 m behind a wall is boxed
// where they would appear if the wall were not there. Camera-only tracks keep
// their detected image box.
void radar_overlay_project_camera(
    const airsoft_track_frame_t *frame,
    int display_width,
    int display_height,
    float camera_hfov_deg,
    float camera_height_m,
    airsoft_overlay_t *overlay);

// Keep only live radar-backed contacts (drop camera-only, coasting and
// last-known memory tracks). Used by the operator's "declutter" view.
void radar_overlay_declutter(airsoft_overlay_t *overlay);

// On-screen contacts the radar sees but the camera does not: players behind
// cover.
uint8_t radar_overlay_count_hidden(const airsoft_overlay_t *overlay);
