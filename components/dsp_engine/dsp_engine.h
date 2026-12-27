#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * DSP limits
 * ============================================================ */

#define DSP_MAX_BANDS          10
#define DSP_NUM_STAGES         (DSP_MAX_BANDS + 1)
#define DSP_NUM_PRESETS        4

/* ============================================================
 * Analog Device Models (v9.1)
 * ============================================================ */

/*
 * User-selectable v9.1 modes:
 * 0 = Natural (all analog coloration models bypassed)
 * 1 = ECC83 / 12AX7 Triode
 * 3 = JFET Class-A Common-Source
 *
 * Retired IDs 2/4/5 are reserved for NVS compatibility. Do not reuse them.
 */
typedef enum {
    DSP_ANALOG_DEVICE_NATURAL = 0,
    DSP_ANALOG_DEVICE_LEGACY_CHARACTER = DSP_ANALOG_DEVICE_NATURAL,
    DSP_ANALOG_DEVICE_ECC83_TRIODE = 1,
    DSP_ANALOG_DEVICE_ECC82_CATHODE_FOLLOWER = 2, /* retired */
    DSP_ANALOG_DEVICE_JFET_CLASS_A = 3,
    DSP_ANALOG_DEVICE_NE5532_FEEDBACK = 4,       /* retired */
    DSP_ANALOG_DEVICE_BJT_CLASS_A = 5,           /* retired */
    DSP_ANALOG_DEVICE_MAX
} dsp_analog_device_model_t;

/* ============================================================
 * Presets
 * ============================================================ */

typedef enum {
    DSP_PRESET_BEO = 0,
    DSP_PRESET_DEVIALET,
    DSP_PRESET_BOSE,
    DSP_PRESET_DIY_PURE,
    DSP_PRESET_MAX
} dsp_preset_id_t;

/* One parametric EQ band */
typedef struct {
    float freq;
    float gain_db;
    float q;
} dsp_band_t;

/* Complete preset */
typedef struct {
    char     name[16];

    uint8_t  num_bands;

    dsp_band_t bands[DSP_MAX_BANDS];

    float shelf_freq;
    float shelf_gain_db;

    float master_gain_db;
} dsp_preset_t;

/* ============================================================
 * Legacy Analog Character bypass-mask API (stages/features are permanently ON)
 * ============================================================ */

#define DSP_CHARACTER_STAGE_1          (1U << 0)
#define DSP_CHARACTER_STAGE_2          (1U << 1)
#define DSP_CHARACTER_STAGE_3          (1U << 2) /* Reserved; bypassed in V5 Lite. */
#define DSP_CHARACTER_STAGE_MASK_ALL   (DSP_CHARACTER_STAGE_1 | DSP_CHARACTER_STAGE_2)

#define DSP_CHARACTER_FEATURE_WARMTH   (1U << 0)
#define DSP_CHARACTER_FEATURE_DETAIL   (1U << 1)
#define DSP_CHARACTER_FEATURE_DRIVE    (1U << 2)
/* V4-only feature bits retained for source/NVS compatibility; ignored in V5. */
#define DSP_CHARACTER_FEATURE_SOFTNESS (1U << 3)
#define DSP_CHARACTER_FEATURE_AIR      (1U << 4)
#define DSP_CHARACTER_FEATURE_MEMORY   (1U << 5)
#define DSP_CHARACTER_FEATURE_SPECTRAL (1U << 6)
#define DSP_CHARACTER_FEATURE_MASK_ALL (DSP_CHARACTER_FEATURE_WARMTH | DSP_CHARACTER_FEATURE_DETAIL | DSP_CHARACTER_FEATURE_DRIVE)

typedef struct {
    uint8_t stage_mask;
    uint8_t feature_mask;
    uint32_t blocks;
    uint32_t stage_avg_us[3]; /* Stage 1, Stage 2, HF refinement. */
    uint32_t stage_max_us[3];
    uint32_t cpu_mhz;
    bool timing_enabled;
} dsp_character_diagnostics_t;

/* Character stages/features are permanently ON; timing counters are runtime-only. */
esp_err_t dsp_engine_set_character_diagnostics(uint8_t stage_mask,
                                               uint8_t feature_mask);
esp_err_t dsp_engine_get_character_diagnostics(dsp_character_diagnostics_t *out);
esp_err_t dsp_engine_set_character_timing_enabled(bool enabled);
bool dsp_engine_get_character_timing_enabled(void);
esp_err_t dsp_engine_get_character_diagnostic_masks(uint8_t *stage_mask,
                                                     uint8_t *feature_mask);

/* ============================================================
 * Analog Character V8 experimental controls and diagnostics
 * ============================================================ */
typedef struct {
    bool enabled;               /* P3 measurement meter state, not P3 controller state. */
    uint32_t blocks;
    float dry_rms;              /* Smoothed post-PEQ programme reference, linear full scale. */
    float harmonic_rms;         /* Smoothed core residual after 80 Hz LR4 HPF/sag plus HF Presence. */
    float harmonic_to_dry_pct;  /* Smoothed generated-residual RMS / dry RMS * 100; not THD. */
    float stage1_harmonic_rms;  /* Stage 1 residual RMS after the 80 Hz HPF and sag. */
    float stage1_to_band_pct;   /* Stage 1 residual RMS / its 80-450 Hz source-band RMS. */
    float stage2_harmonic_rms;  /* Stage 2 residual RMS after the 80 Hz HPF and sag. */
    float stage2_to_band_pct;   /* Stage 2 residual RMS / its 250-1400 Hz source-band RMS. */
    float hf_air_source_rms;    /* Legacy metric name: source RMS in the HF A 2-5 kHz band. */
    float hf_air_harmonic_rms;  /* Legacy metric name: HF Presence residual RMS; HF A/B excluded. */
    float hf_air_to_band_pct;   /* Legacy metric name: HF Presence residual RMS / source RMS. */
    float inband_dry_rms;       /* Post-PEQ dry RMS filtered to 80-1400 Hz. */
    float inband_harmonic_rms;  /* Character core residual RMS in the 80-1400 Hz band. */
    float inband_harmonic_to_dry_pct; /* Core residual / 80-1400 Hz dry RMS * 100. */
    float p1_activity_pct;      /* Average normalized transient detector activity, latest block. */
    float p2_activity_pct;      /* Average normalized cross-band dominance, latest block. */
    float p12_h2_reduction_pct; /* Actual combined P1/P2 H2 reduction after safety clamp. */
    float p12_h3_reduction_pct; /* Actual combined P1/P2 H3 reduction after safety clamp. */
    float p3_applied_reduction_pct; /* Current linked P3 harmonic-only gain reduction. */
} dsp_character_v8_p3_metrics_t;

typedef struct {
    bool p1_enabled;
    uint8_t p1_strength_pct;        /* 0..100: transient-aware H2/H3 control. */
    bool p2_enabled;
    uint8_t p2_strength_pct;        /* 0..100: cross-band harmonic allocation. */
    bool p3_enabled;
    uint8_t p3_budget_pct;          /* 5..80: generated-residual RMS / dry RMS. */
    uint8_t p3_max_reduction_pct;   /* 0..50: maximum harmonic-only gain reduction. */
} dsp_character_v8_config_t;

typedef struct {
    uint16_t h2_density_x100; /* Fixed at 400 (4x) for Character H2 output. */
    uint16_t h3_density_x100; /* Fixed at 400 (4x) for Character H3 output. */
} dsp_character_density_t;

/* Runtime controls; per-preset NVS persistence is owned by dsp_api. */
esp_err_t dsp_engine_set_character_v8_config(
    const dsp_character_v8_config_t *config);
esp_err_t dsp_engine_get_character_v8_config(
    dsp_character_v8_config_t *out);

/* Compatibility API: density is immutable at 4x; setter accepts only 400/400. */
esp_err_t dsp_engine_set_character_density(
    const dsp_character_density_t *config);
esp_err_t dsp_engine_get_character_density(
    dsp_character_density_t *out);

/* P3 meter is observational only and independent of the P3 controller. */
esp_err_t dsp_engine_set_character_v8_p3_meter(bool enabled);
esp_err_t dsp_engine_get_character_v8_p3_metrics(
    dsp_character_v8_p3_metrics_t *out);

/* ============================================================
 * Analog Character Engine V5.1 Lite
 * Two-stage polynomial waveshaper + mean-square tracking and optional controls.
 * V5.1 adds versioned NVS migration for the appended controls.
 * ============================================================ */

typedef enum {
    DSP_CHARACTER_CUSTOM    = 0,
    DSP_CHARACTER_NEARFIELD = 1, /* A: 60–80 cm listening */
    DSP_CHARACTER_ROOM      = 2, /* B: room-filling listening */
    /* Legacy aliases retain the existing NVS/API numeric representation. */
    DSP_CHARACTER_TUBE      = DSP_CHARACTER_NEARFIELD,
    DSP_CHARACTER_BRITISH   = DSP_CHARACTER_ROOM
} dsp_character_mode_t;

typedef struct {
    bool enabled;
    dsp_character_mode_t mode;
    float warmth_pct;   /* 0..100: normalized H2/body amount */
    float detail_pct;   /* 0..100: normalized H3/detail amount */
    float drive_pct;    /* 0..100: overall harmonic mix multiplier */
    float softness_pct; /* Reserved V4 field; ignored by V5 Lite. */
    float air_pct;      /* Legacy NVS slot: HF Harmonic Presence amount, 0..100%; layout unchanged. */
    float memory_pct;   /* Reserved V4 field; ignored by V5 Lite. */
    float spectral_pct; /* Reserved V4 field; ignored by V5 Lite. */

    /* V5.1 Lite controls; defaults are OFF to preserve V5 Lite voicing. */
    bool harmonic_interaction_enabled;
    float harmonic_interaction_pct; /* 0..100: Stage 1 -> Stage 2 coupling */
    bool dynamic_saturation_enabled;
    float dynamic_saturation_pct;   /* 0..100: level-dependent harmonic drive */
} dsp_character_t;

/* ============================================================
 * Engine
 * ============================================================ */

esp_err_t dsp_engine_init(void);

/* Global analog circuit model selection; persisted by dsp_api in its own NVS key. */
esp_err_t dsp_engine_set_analog_device_model(dsp_analog_device_model_t model);
dsp_analog_device_model_t dsp_engine_get_analog_device_model(void);
const char *dsp_engine_analog_device_model_name(dsp_analog_device_model_t model);

/* Request audio-task-owned filter/history reset at the next PCM block. */
void dsp_engine_request_stream_reset(void);

/* Process stereo PCM16.
 *
 * pcm_in   : interleaved stereo PCM16
 * len_bytes: input size in bytes
 * out_len  : output size in bytes
 *
 * Return:
 *   input pointer when bypassed
 *   internal scratch buffer when DSP is active
 */
const uint8_t *dsp_engine_process(const uint8_t *pcm_in,
                                  size_t len_bytes,
                                  size_t *out_len);

/* In-place compatibility path: PCM16 input/output. */
void dsp_engine_process_inplace(uint8_t *pcm, size_t len_bytes);

/* Real-time float path: PCM16 input expands in-place to interleaved float32.
 * output_capacity_bytes must be at least (input_len_bytes / 4) * 8.
 */
esp_err_t dsp_engine_process_f32_inplace(
    uint8_t *buffer,
    size_t input_len_bytes,
    size_t output_capacity_bytes,
    size_t *output_len_bytes);

/* ============================================================
 * DSP enable
 * ============================================================ */

esp_err_t dsp_engine_set_enabled(bool enabled);
bool      dsp_engine_get_enabled(void);

/* Volume monitor for optional loudness logic; actual AirPlay gain is applied after Spatial in I2S. */
esp_err_t dsp_engine_set_output_volume(float volume);
float     dsp_engine_get_output_volume(void);

/* Low-volume compensation; state is stored with the selected preset. OFF by default. */
esp_err_t dsp_engine_set_dynamic_loudness(bool enabled);
bool      dsp_engine_get_dynamic_loudness(void);
esp_err_t dsp_engine_set_dynamic_bass_max_db(uint8_t max_db);
uint8_t   dsp_engine_get_dynamic_bass_max_db(void);
esp_err_t dsp_engine_set_dynamic_loudness_calibration(
    uint8_t reference_spl_db, float reference_gain);
void dsp_engine_get_dynamic_loudness_calibration(
    uint8_t *reference_spl_db, float *reference_gain);

/* ============================================================
 * Active preset
 * ============================================================ */

/* Original API */
esp_err_t       dsp_engine_select_preset(dsp_preset_id_t id);
dsp_preset_id_t dsp_engine_get_active_preset(void);

/* Compatibility API used by dsp_api.c */
esp_err_t dsp_engine_set_active(dsp_preset_id_t id);
dsp_preset_id_t dsp_engine_get_active(void);
esp_err_t dsp_engine_save_active(void);

/* ============================================================
 * Preset editing
 * ============================================================ */

esp_err_t dsp_engine_set_band(dsp_preset_id_t id,
                              uint8_t band_idx,
                              float freq,
                              float gain_db,
                              float q);

esp_err_t dsp_engine_set_shelf(dsp_preset_id_t id,
                               float freq,
                               float gain_db);

esp_err_t dsp_engine_set_master(dsp_preset_id_t id,
                                float gain_db);

esp_err_t dsp_engine_get_preset(dsp_preset_id_t id,
                                dsp_preset_t *out);

const char *dsp_engine_preset_name(dsp_preset_id_t id);

/* ============================================================
 * Preset persistence
 * ============================================================ */

esp_err_t dsp_engine_save_preset(dsp_preset_id_t id);
esp_err_t dsp_engine_reset_preset(dsp_preset_id_t id);

/* Analog Character */
esp_err_t dsp_engine_set_character(const dsp_character_t *config);
esp_err_t dsp_engine_get_character(dsp_character_t *out);
esp_err_t dsp_engine_set_character_profile(dsp_character_mode_t mode);
esp_err_t dsp_engine_save_character(void);

/* HF V2 hybrid controls; persisted per preset by dsp_api. */
typedef struct {
    bool soft_decision_enabled; /* Smooth graded transient control curve. */
    bool stereo_link_enabled;   /* One shared detector/gain for L/R. */
    bool spectral_flux_enabled; /* Low-cost block-to-block sub-band energy flux. */
} dsp_character_hf_v2_t;

esp_err_t dsp_engine_set_character_hf_v2(const dsp_character_hf_v2_t *config);
esp_err_t dsp_engine_get_character_hf_v2(dsp_character_hf_v2_t *out);

/* High-frequency refinement controls; stored with the selected preset by dsp_api. */
esp_err_t dsp_engine_set_character_hf(
    bool a_enabled, bool b_enabled, uint8_t a_strength_pct, uint8_t b_strength_pct);
esp_err_t dsp_engine_get_character_hf(
    bool *a_enabled, bool *b_enabled, uint8_t *a_strength_pct, uint8_t *b_strength_pct);

#ifdef __cplusplus
}
#endif