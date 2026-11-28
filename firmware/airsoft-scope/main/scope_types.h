#pragma once

#include <stdbool.h>
#include <stdint.h>

#define AIRSOFT_MAX_TARGETS 5
#define AIRSOFT_MAX_TRACKS 5
#define AIRSOFT_MAX_CAMERA_DETECTIONS 5

typedef enum {
    AIRSOFT_TRACK_SOURCE_NONE = 0,
    AIRSOFT_TRACK_SOURCE_RADAR = 1 << 0,
    AIRSOFT_TRACK_SOURCE_CAMERA = 1 << 1,
    AIRSOFT_TRACK_SOURCE_PREDICTED = 1 << 2,
    // Lost long enough that motion prediction stopped: the player's
    // last-known position, held so someone who stops moving behind cover
    // does not simply vanish from the display.
    AIRSOFT_TRACK_SOURCE_MEMORY = 1 << 3,
} airsoft_track_source_t;

typedef struct {
    float x_m;
    float y_m;
    float speed_mps;   // LD2450 Doppler speed (sign as reported by the module)
    bool valid;
} airsoft_target_t;

typedef struct {
    airsoft_target_t targets[AIRSOFT_MAX_TARGETS];
    uint8_t count;
    bool region_present[3];
    bool has_regions;
    uint64_t updated_us;
} airsoft_radar_frame_t;

// A lightweight visual-motion observation. The camera supplies a reliable
// bearing and image-space location, but no range; range is acquired when a
// radar observation is associated with the same persistent track.
typedef struct {
    float bearing_deg;
    float confidence;
    int16_t center_x;
    int16_t center_y;
    int16_t width;
    int16_t height;
    bool valid;
} airsoft_camera_detection_t;

typedef struct {
    airsoft_camera_detection_t detections[AIRSOFT_MAX_CAMERA_DETECTIONS];
    uint8_t count;
    bool global_motion;
    uint64_t updated_us;
} airsoft_camera_frame_t;

typedef struct {
    uint8_t id;
    uint8_t source_flags;
    float x_m;
    float y_m;
    float velocity_x_mps;
    float velocity_y_mps;
    float range_m;
    float bearing_deg;
    float confidence;
    int16_t image_x;
    int16_t image_y;
    int16_t image_width;
    int16_t image_height;
    uint32_t age_ms;
    uint32_t unseen_ms;      // time since the last radar or camera observation
    bool range_valid;
    bool valid;
} airsoft_track_t;

typedef struct {
    airsoft_track_t tracks[AIRSOFT_MAX_TRACKS];
    uint8_t count;
    uint64_t updated_us;
} airsoft_track_frame_t;

typedef struct {
    int16_t x;
    int16_t y;               // marker point (chest height in perspective mode)
    int16_t box_width;
    int16_t box_height;
    int16_t box_cy;          // vertical centre of the box / silhouette
    float range_m;
    float closing_mps;       // > 0 when the contact is moving toward the scope
    uint32_t unseen_ms;
    float bearing_deg;
    float confidence;
    uint8_t track_id;
    uint8_t source_flags;
    bool range_valid;
    bool offscreen;
    bool perspective;        // box is a person silhouette at true camera geometry
    bool valid;
} airsoft_overlay_blip_t;

typedef struct {
    airsoft_overlay_blip_t blips[AIRSOFT_MAX_TARGETS];
    uint8_t count;
} airsoft_overlay_t;
