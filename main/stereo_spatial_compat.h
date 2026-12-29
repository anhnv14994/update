#pragma once

/*
 * Compatibility-only definitions for legacy Character profile snapshots.
 * Stereo Spatial DSP has been removed from the firmware. These values keep
 * old NVS profile layouts readable without linking or running the processor.
 */
#include <stdbool.h>

typedef enum {
    STEREO_SPATIAL_MODE_OFF = 0,
    STEREO_SPATIAL_MODE_NATURAL = 1,
    STEREO_SPATIAL_MODE_WIDE = 2
} stereo_spatial_mode_t;

typedef struct stereo_spatial_ctx stereo_spatial_ctx_t;

typedef struct {
    stereo_spatial_mode_t mode;
    bool enable_width_eq;
    bool enable_decorrelator;
} stereo_spatial_config_t;

static inline void stereo_spatial_get_config(
    const stereo_spatial_ctx_t *ctx,
    stereo_spatial_config_t *cfg)
{
    (void)ctx;
    if (cfg) {
        cfg->mode = STEREO_SPATIAL_MODE_OFF;
        cfg->enable_width_eq = false;
        cfg->enable_decorrelator = false;
    }
}

static inline void stereo_spatial_set_config(
    stereo_spatial_ctx_t *ctx,
    const stereo_spatial_config_t *cfg)
{
    (void)ctx;
    (void)cfg;
}
