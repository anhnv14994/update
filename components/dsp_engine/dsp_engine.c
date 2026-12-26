#include "dsp_engine.h"
#include "esp_attr.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <stdatomic.h>

#include "esp_cpu.h"
#include "sdkconfig.h"

#if CONFIG_DSP_PEQ_USE_ESP_DSP || CONFIG_DSP_PEQ_USE_ESP_DSP_AES3
#include "dsps_biquad.h"
#endif

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"


static const char *TAG = "dsp_engine";


/* ============================================================
 * Constants
 * ============================================================ */

#define DSP_SAMPLE_RATE_HZ   44100.0f

/* Fixed subsonic protection: 4th-order Butterworth HPF, always active. */
#define DSP_SUBSONIC_HPF_HZ       30.0f
#define DSP_SUBSONIC_HPF_Q1       0.541196100146197f
#define DSP_SUBSONIC_HPF_Q2       1.306562964876377f

#define DSP_NVS_NAMESPACE    "dsp_cfg"
#define DSP_NVS_KEY_ENABLED  "enabled"
#define DSP_NVS_KEY_ACTIVE   "active"
#define DSP_SCRATCH_MAX_BYTES 2048U
#define DSP_MAX_FRAMES (DSP_SCRATCH_MAX_BYTES / 4U)
#define DSP_PEQ_TRANSITION_SAMPLES 441U /* 10 ms at 44.1 kHz */

#define DSP_PRESET_MAGIC     0x44535031u   /* "DSP1" */
#define DSP_PRESET_VERSION   2u


#define DSP_CHARACTER_MAGIC   0x43485231u   /* "CHR1" */
#define DSP_CHARACTER_VERSION 3u
#define DSP_NVS_KEY_CHARACTER "character"


/* ============================================================
 * Biquad
 * ============================================================ */

typedef struct {
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
} biquad_coef_t;


typedef struct {
    float z1;
    float z2;
} biquad_state_t;


/* ============================================================
 * NVS blobs
 * ============================================================ */

typedef struct {
    uint32_t      magic;
    uint32_t      version;
    dsp_preset_t  preset;
} dsp_preset_blob_t;


typedef struct {
    uint32_t          magic;
    uint32_t          version;
    dsp_character_t   character;
} dsp_character_blob_t;

/* Exact V5 Lite / Character NVS V2 layout for backward migration. */
typedef struct {
    bool enabled;
    dsp_character_mode_t mode;
    float warmth_pct;
    float detail_pct;
    float drive_pct;
    float softness_pct;
    float air_pct;
    float memory_pct;
    float spectral_pct;
} dsp_character_v5_legacy_t;

typedef struct {
    uint32_t magic;
    uint32_t version;
    dsp_character_v5_legacy_t character;
} dsp_character_v5_legacy_blob_t;

/* Exact V3/V2 persisted layout: do not change this migration structure. */
typedef struct {
    bool enabled;
    dsp_character_mode_t mode;
    float warmth_pct;
    float detail_pct;
    float drive_pct;
    float softness_pct;
    float air_pct;
} dsp_character_v3_legacy_t;

typedef struct {
    uint32_t magic;
    uint32_t version;
    dsp_character_v3_legacy_t character;
} dsp_character_v3_legacy_blob_t;


/* ============================================================
 * Runtime state
 * ============================================================ */

static SemaphoreHandle_t s_lock = NULL;

static bool            s_enabled = true;
static dsp_preset_id_t s_active  = DSP_PRESET_BEO;

static dsp_preset_t s_presets[DSP_NUM_PRESETS];


/* ============================================================
 * Active PEQ chain
 * ============================================================ */

static uint8_t        s_active_num_stages = 0;
static biquad_coef_t  s_active_coefs[DSP_NUM_STAGES];

static float          s_active_master_linear = 1.0f;
static float          s_active_low_peak_eq_gain_db = 0.0f;
static float          s_active_high_peak_eq_gain_db = 0.0f;

/*
 * PEQ coefficient transitions use a 10 ms per-sample ramp. The Schur-stable
 * denominator region for normalized biquad coefficients is convex, so
 * interpolation between valid PEQ coefficients retains stable poles.
 * Experimental ESP-DSP backends remain block based and do not use this path.
 */
#if !CONFIG_DSP_PEQ_USE_ESP_DSP && !CONFIG_DSP_PEQ_USE_ESP_DSP_AES3
static biquad_coef_t s_peq_runtime_coefs[DSP_NUM_STAGES];
static biquad_coef_t s_peq_target_coefs[DSP_NUM_STAGES];
static biquad_coef_t s_peq_coef_steps[DSP_NUM_STAGES];
static uint32_t s_peq_transition_remaining = 0;
static uint8_t s_peq_target_num_stages = 0;
static bool s_peq_runtime_initialized = false;
#endif

#if CONFIG_DSP_PEQ_USE_ESP_DSP_AES3
/*
 * Experimental ESP32-S3 mono biquad path. Two planar channels allow
 * dsps_biquad_f32() to select the S3 AES3 implementation when the
 * resolved ESP-DSP package has it and optimized kernels are enabled.
 */
#define DSP_PEQ_MAX_FRAMES (DSP_SCRATCH_MAX_BYTES / (2U * sizeof(int16_t)))
static float s_peq_left[DSP_PEQ_MAX_FRAMES];
static float s_peq_right[DSP_PEQ_MAX_FRAMES];
static float s_peq_state[DSP_NUM_STAGES][2][2]; /* [stage][L/R][w0,w1] */
#elif CONFIG_DSP_PEQ_USE_ESP_DSP
/*
 * Experimental interleaved stereo float block + ESP-DSP SF32 kernel.
 * Holds the largest 2048-byte RAOP PCM block (512 stereo frames).
 */
#define DSP_PEQ_MAX_FLOATS (DSP_SCRATCH_MAX_BYTES / sizeof(int16_t))
static float s_peq_interleaved[DSP_PEQ_MAX_FLOATS];
static float s_peq_state[DSP_NUM_STAGES][4]; /* w0L,w1L,w0R,w1R */
#else
static biquad_state_t s_state[DSP_NUM_STAGES][2];
#endif

/* Two cascaded 2nd-order sections form a 4th-order Butterworth HPF. */
static biquad_coef_t  s_subsonic_hpf_coefs[2];
static biquad_state_t s_subsonic_hpf_state[2][2]; /* [L/R][section] */


/* ============================================================
 * Scratch buffer
 * ============================================================ */

static uint8_t *s_scratch = NULL;
static size_t   s_scratch_len = 0;
/* Max 512 stereo frames, owned by the single DSP producer task. */
static float s_float_output[DSP_MAX_FRAMES * 2U];


/* ============================================================
 * Analog Character runtime
 * ============================================================ */

static dsp_character_t s_character = {
    .enabled      = false, /* Preserve the existing sound after firmware update. */
    .mode         = DSP_CHARACTER_CUSTOM,
    .warmth_pct   = 0.0f,
    .detail_pct   = 0.0f,
    .drive_pct    = 0.0f,
    .softness_pct = 0.0f,
    .air_pct      = 0.0f,
};

#define CHARACTER_STAGE_COUNT 2
#if defined(CONFIG_DSP_CHARACTER_USE_ADAA) && CONFIG_DSP_CHARACTER_USE_ADAA
#define CHARACTER_HARMONIC_GAIN_COMP 1.000f
#else
/* Offline float32 comparison indicated +4-5% gain compensation for direct polynomial. */
#define CHARACTER_HARMONIC_GAIN_COMP 1.045f
#endif

typedef struct {
    biquad_coef_t input_hpf;
    biquad_coef_t input_lpf;
    float ms_alpha;
    float fast_level_attack_alpha;
    float fast_level_release_alpha;
    float slow_level_attack_alpha;
    float slow_level_release_alpha;
} character_stage_filter_t;

typedef struct {
    character_stage_filter_t stage[CHARACTER_STAGE_COUNT];
    /* The identical residual HPF is shared after summing both stage outputs. */
    biquad_coef_t residual_hpf[2]; /* 80 Hz, 4th-order Linkwitz-Riley */
    /* HF source bands for transient A/B and the separate gated HF Harmonic Presence path. */
    biquad_coef_t hf_band_a; /* 2–5 kHz, centered at 3.16 kHz */
    biquad_coef_t hf_band_b; /* 5–10 kHz, centered at 7.07 kHz */
    biquad_coef_t hf_air_band; /* Legacy name: HF Presence window centered at 6.32 kHz, Q=0.80. */
    float hf_air_alpha;
    float sag_attack_alpha;
    float sag_release_alpha;
    float hf_fast_attack_alpha;
    float hf_fast_release_alpha;
    float hf_slow_attack_alpha;
    float hf_slow_release_alpha;
    float hf_mix_alpha;
    float loudness_gain_alpha;
    float loudness_low_alpha;
} character_filter_coef_t;

typedef struct {
    biquad_state_t input_hpf[2];
    biquad_state_t input_lpf[2];
    float mean_square[2];
    float fast_level[2];
    float slow_level[2];
    bool p1_level_valid[2];
#if defined(CONFIG_DSP_CHARACTER_USE_ADAA) && CONFIG_DSP_CHARACTER_USE_ADAA
    float prev_x[2];
    float prev_band_power[2];
    float prev_even_gain[2];
    float prev_odd_gain[2];
    float prev_mean_square[2];
    bool adaa_valid[2];
#endif
} character_stage_state_t;

typedef struct {
    character_stage_state_t stage[CHARACTER_STAGE_COUNT];
    float warmth;
    float detail;
    float drive;
    float interaction;
    float dynamic_saturation;
    float air_harmonic;
    float sag_envelope;
    float sag_gain;
    float v8_p3_dry_env;
    float v8_p3_harmonic_env;
    float v8_p3_stage1_harmonic_env;
    float v8_p3_stage1_dry_env;
    float v8_p3_stage1_h2_env;
    float v8_p3_stage1_h3_env;
    float v8_p3_stage2_harmonic_env;
    float v8_p3_stage2_dry_env;
    float v8_p3_stage2_h2_env;
    float v8_p3_stage2_h3_env;
    float v8_p3_hf_air_harmonic_env;
    float v8_p3_hf_air_source_env;
    float v8_p3_hf_pre_character_source_env;
    float v8_p3_hf_character_component_env;
    float h2_density_scale;
    float h3_density_scale;
    float v8_p3_inband_dry_env;
    float v8_p3_inband_harmonic_env;
    float v8_p3_gain;
    float v8_p1_amount;
    float v8_p2_amount;
    bool running;
} character_state_t;

typedef struct {
    float h2_gain[CHARACTER_STAGE_COUNT];
    float h3_gain[CHARACTER_STAGE_COUNT];
    float im_guard_amount;
    float dynamic_scale;
    float interaction_scale;
} character_gain_coeffs_t;


static character_filter_coef_t s_character_filters;
static character_state_t s_character_state = {
    .sag_gain = 1.0f,
    .v8_p3_gain = 1.0f,
    .h2_density_scale = 4.0f,
    .h3_density_scale = 4.0f,
};
static biquad_state_t s_character_residual_hpf[2][2]; /* [L/R][section] */
/* Meter-only per-stage residual filters preserve attribution without changing
 * the shared production residual filter or the P3 control signal. */
static biquad_state_t s_character_v8_stage_residual_hpf[2][2][2]; /* [stage][L/R][section] */
static biquad_state_t s_character_v8_stage_order_residual_hpf[2][2][2][2]; /* [H2/H3][stage][L/R][section] */
static biquad_state_t s_character_v8_stage_source_state[2][2][2]; /* [stage][L/R][HPF,LPF] */
static biquad_state_t s_character_v8_inband_state[2][2]; /* [L/R][HPF80, LPF1400] */
static biquad_state_t s_character_v8_inband_harmonic_lpf[2]; /* core residual LPF1400 */
/* Meter-only 2-5 kHz paths isolate source before Character and its added component. */
static biquad_state_t s_character_v8_hf_pre_character_band_a[2];
static biquad_state_t s_character_v8_hf_character_component_band_a[2];

/* Audio-task-owned state; no allocation, locks, or NVS writes in the PCM path. */
typedef struct {
    biquad_state_t band_a[2];
    biquad_state_t band_b[2];
    biquad_state_t air_band[2];
    float air_mean_square[2];
    float fast_env_a[2];
    float slow_env_a[2];
    float fast_env_b[2];
    float slow_env_b[2];
    float fast_env_a_link;
    float slow_env_a_link;
    float fast_env_b_link;
    float slow_env_b_link;
    float prev_block_power_a;
    float prev_block_power_b;
    float flux_env_a;
    float flux_env_b;
    bool stereo_link_state;
    float mix_a;
    float mix_b;
    bool b_state_active;
    bool air_state_active;
    bool history_active;
} character_hf_state_t;
static character_hf_state_t s_character_hf_state;
static _Atomic bool s_character_hf_a_enabled = false;
static _Atomic bool s_character_hf_b_enabled = false;
static _Atomic uint32_t s_character_hf_a_strength_pct = 0;
static _Atomic uint32_t s_character_hf_b_strength_pct = 0;
static _Atomic bool s_character_hf_v2_soft_decision = true;
static _Atomic bool s_character_hf_v2_stereo_link = false;
static _Atomic bool s_character_hf_v2_spectral_flux = false;

/* AirPlay volume is kept out of the PCM16 path until final output quantization. */
static _Atomic uint32_t s_output_volume_q = 50000U; /* preserve RAOP's 0.05 startup level */
static _Atomic bool s_dynamic_loudness_enabled = false;
static _Atomic uint32_t s_dynamic_bass_max_db = 4U; /* 0..5 dB, saved per preset */
static _Atomic uint32_t s_dynamic_reference_spl_db = 0U; /* 0 = estimated, not SPL calibrated */
static _Atomic uint32_t s_dynamic_reference_gain_q = 500000U; /* 0.5x effective gain */

typedef struct {
    float low_lp[2];
    float bass_gain;
    float master_gain;
    bool filter_initialized[2];
} dsp_output_state_t;

static dsp_output_state_t s_output_state = {
    .bass_gain = 1.0f,
    .master_gain = 1.0f,
};

/* Third diagnostic slot measures the optional HF refinement path. */
#define DSP_CHARACTER_DIAG_SLOTS 3U
/* Legacy A/B masks are compile-time fixed ON; timing counters remain runtime-only. */
static _Atomic uint32_t s_character_diag_blocks = 0;
static _Atomic uint32_t s_character_diag_stage_total_us[DSP_CHARACTER_DIAG_SLOTS] = {0};
static _Atomic uint32_t s_character_diag_stage_max_us[DSP_CHARACTER_DIAG_SLOTS] = {0};
/* Runtime opt-in; remains OFF after boot so stable playback pays no profiling cost. */
static _Atomic bool s_character_timing_enabled = false;

/* V8 P3 meter is observational only; the separate controller is also default OFF. */
static _Atomic bool s_character_v8_p3_meter_enabled = false;
static _Atomic uint32_t s_character_v8_p3_meter_blocks = 0;
static _Atomic uint32_t s_character_v8_p3_dry_rms_q = 0;
static _Atomic uint32_t s_character_v8_p3_harmonic_rms_q = 0;
static _Atomic uint32_t s_character_v8_p3_ratio_q = 0;
static _Atomic uint32_t s_character_v8_stage1_source_rms_q = 0;
static _Atomic uint32_t s_character_v8_stage1_rms_q = 0;
static _Atomic uint32_t s_character_v8_stage1_h2_rms_q = 0;
static _Atomic uint32_t s_character_v8_stage1_h3_rms_q = 0;
static _Atomic uint32_t s_character_v8_stage1_ratio_q = 0;
static _Atomic uint32_t s_character_v8_stage2_source_rms_q = 0;
static _Atomic uint32_t s_character_v8_stage2_rms_q = 0;
static _Atomic uint32_t s_character_v8_stage2_h2_rms_q = 0;
static _Atomic uint32_t s_character_v8_stage2_h3_rms_q = 0;
static _Atomic uint32_t s_character_v8_stage2_ratio_q = 0;
static _Atomic uint32_t s_character_v8_hf_pre_character_source_rms_q = 0;
static _Atomic uint32_t s_character_v8_hf_character_component_rms_q = 0;
static _Atomic uint32_t s_character_v8_hf_character_to_pre_ratio_q = 0;
static _Atomic uint32_t s_character_v8_hf_post_to_pre_ratio_q = 0;
static _Atomic uint32_t s_character_v8_hf_air_source_rms_q = 0;
static _Atomic uint32_t s_character_v8_hf_air_rms_q = 0;
static _Atomic uint32_t s_character_v8_hf_air_ratio_q = 0;
static _Atomic uint32_t s_character_v8_inband_dry_rms_q = 0;
static _Atomic uint32_t s_character_v8_inband_harmonic_rms_q = 0;
static _Atomic uint32_t s_character_v8_inband_ratio_q = 0;
/* Latest-block AHC activity diagnostics; q = average fraction * 1000. */
static _Atomic uint32_t s_character_v8_p1_activity_q = 0;
static _Atomic uint32_t s_character_v8_p2_activity_q = 0;
static _Atomic uint32_t s_character_v8_p12_h2_cut_q = 0;
static _Atomic uint32_t s_character_v8_p12_h3_cut_q = 0;
static _Atomic uint32_t s_character_v8_p3_reduction_q = 0;
#define CHARACTER_V8_METRIC_SCALE 1000000.0f

/* V8 P1-P3 controls: process-local only; deliberately excluded from NVS blobs. */
static _Atomic bool s_character_v8_p1_enabled = false;
static _Atomic uint32_t s_character_v8_p1_strength_pct = 50U;
static _Atomic bool s_character_v8_p2_enabled = false;
static _Atomic uint32_t s_character_v8_p2_strength_pct = 50U;
static _Atomic bool s_character_v8_p3_enabled = false;
static _Atomic uint32_t s_character_v8_p3_budget_pct = 25U;
static _Atomic uint32_t s_character_v8_p3_max_reduction_pct = 30U;
#define CHARACTER_HARMONIC_DENSITY_X100 400U
/* V8.6 diagnostic sweep controls: process-local only, reset to 4x at boot. */
static _Atomic uint32_t s_character_h2_density_x100 = CHARACTER_HARMONIC_DENSITY_X100;
static _Atomic uint32_t s_character_h3_density_x100 = CHARACTER_HARMONIC_DENSITY_X100;
static _Atomic uint32_t s_character_v8_meter_generation = 0U;
static uint32_t s_character_v8_meter_generation_seen = UINT32_MAX;
#define CHARACTER_HARMONIC_INTERACTION_MULTIPLIER 4.0f
#define CHARACTER_DYNAMIC_SATURATION_SCALE 0.32f
#define CHARACTER_HF_PRESENCE_GAIN 0.40f
#define CHARACTER_HF_TRANSIENT_GAIN_MULTIPLIER 4.0f

/* Audio-task-owned state used to clear stale histories after a test bypass. */
static uint8_t s_character_active_stage_mask = 0;
static _Atomic bool s_stream_reset_requested = false;


/* ============================================================
 * Factory presets
 *
 * DO NOT CHANGE THESE VALUES.
 * ============================================================ */

static const dsp_preset_t s_factory_presets[DSP_NUM_PRESETS] = {

    /* =========================================================
     * B&O — Vocal / Ballad
     * Vocal forward, smooth mid, controlled deep bass,
     * airy but non-harsh treble.
     * ========================================================= */
    [DSP_PRESET_BEO] = {
        .name = "B&O/Vocal",
        .num_bands = 10,

        .bands = {
            {   35.0f,  1.5f, 0.75f },
            {   70.0f,  1.0f, 1.00f },
            {  120.0f, -0.8f, 1.20f },
            {  250.0f, -1.2f, 1.40f },
            {  500.0f,  0.5f, 1.30f },
            { 1200.0f,  1.2f, 1.40f },
            { 2500.0f,  1.8f, 1.50f },
            { 4500.0f,  0.8f, 1.60f },
            { 8000.0f, -0.5f, 1.20f },
            { 14000.0f, 1.5f, 0.70f },
        },

        .shelf_freq = 16000.0f,
        .shelf_gain_db = 0.8f,
        .master_gain_db = -6.0f,
    },


    /* =========================================================
     * DEVIALET — EDM / Trance / Fast
     * Tight punch, deep controlled sub, fast kick/bass,
     * clean low-mid and energetic upper attack.
     * ========================================================= */
    [DSP_PRESET_DEVIALET] = {
        .name = "DEVIALET/TRANCE",
        .num_bands = 10,

        .bands = {
            {   32.0f,  2.5f, 0.85f },
            {   55.0f,  2.0f, 1.30f },
            {   90.0f,  1.5f, 1.70f },
            {  180.0f, -1.5f, 1.80f },
            {  350.0f, -1.0f, 1.50f },
            {  800.0f, -0.3f, 1.20f },
            { 2000.0f,  0.8f, 1.50f },
            { 4000.0f,  1.5f, 1.70f },
            { 8000.0f,  1.0f, 1.50f },
            { 15000.0f, 1.8f, 0.75f },
        },

        .shelf_freq = 16000.0f,
        .shelf_gain_db = 0.8f,
        .master_gain_db = -6.0f,
    },


    /* =========================================================
     * BOSE — EDM House / Warm / Vocal
     * Fuller bass, softer resonance, warm body,
     * vocal remains present above the bass.
     * ========================================================= */
    [DSP_PRESET_BOSE] = {
        .name = "BOSE/HOUSE",
        .num_bands = 10,

        .bands = {
            {   35.0f,  2.0f, 0.70f },
            {   60.0f,  2.5f, 0.90f },
            {  100.0f,  2.0f, 1.00f },
            {  180.0f,  0.5f, 1.20f },
            {  300.0f, -1.0f, 1.40f },
            {  700.0f,  0.2f, 1.20f },
            { 1800.0f,  1.5f, 1.30f },
            { 3200.0f,  1.2f, 1.50f },
            { 7000.0f, -0.5f, 1.20f },
            { 13000.0f, 1.0f, 0.70f },
        },

        .shelf_freq = 16000.0f,
        .shelf_gain_db = 0.5f,
        .master_gain_db = -6.0f,
    },


    /* =========================================================
     * DIY PURE — Instruments
     * Natural / neutral / low coloration.
     * Preserve timbre and harmonic structure of instruments.
     * ========================================================= */
    [DSP_PRESET_DIY_PURE] = {
        .name = "Musical",
        .num_bands = 10,

        .bands = {
            {   35.0f,  0.5f, 0.70f },
            {   70.0f,  0.5f, 0.90f },
            {  120.0f,  0.0f, 1.00f },
            {  250.0f, -0.5f, 1.20f },
            {  500.0f,  0.3f, 1.20f },
            { 1000.0f,  0.3f, 1.20f },
            { 2000.0f,  0.5f, 1.30f },
            { 4000.0f,  0.3f, 1.30f },
            { 8000.0f,  0.0f, 1.00f },
            { 14000.0f, 0.5f, 0.70f },
        },

        .shelf_freq = 16000.0f,
        .shelf_gain_db = 0.3f,
        .master_gain_db = -6.0f,
    },
};


/* ============================================================
 * Helpers
 * ============================================================ */

static inline float clampf_local(float x, float lo, float hi)
{
    if (x < lo)
        return lo;

    if (x > hi)
        return hi;

    return x;
}

/*
 * C1-continuous soft decision for transient/guard control signals.
 * Callers clamp the input to [0, 1] before entering this helper.
 * Keeping this bounded form branch-free avoids repeating the same clamps
 * in the per-sample HF control path.
 */
static inline float smoothstep01_bounded(float x)
{
    return x * x * (3.0f - 2.0f * x);
}

/*
 * Fast positive reciprocal for bounded HF detector denominators.
 * The bit-level seed is refined twice with Newton-Raphson. Inputs here are
 * strictly positive (each call site adds a 0.0005f or larger offset), finite,
 * and in the normal-float range. Two iterations keep relative error very low
 * while avoiding repeated software float-division helpers in the sample loop.
 */
static inline float reciprocal_positive_approx(float x)
{
    union {
        float f;
        uint32_t u;
    } input = { .f = x }, estimate;

    estimate.u = 0x7EF311C3U - input.u;
    float y = estimate.f;
    y = y * (2.0f - x * y);
    y = y * (2.0f - x * y);
    return y;
}

/* Audio-task-owned PRNG: TPDF dither at the Float -> PCM16 boundary. */
static uint32_t s_dsp_dither_rng = 0xA341316CU;

static inline float dsp_tpdf_dither_lsb(void)
{
    s_dsp_dither_rng = s_dsp_dither_rng * 1664525U + 1013904223U;
    const float a = (float)(s_dsp_dither_rng >> 8) * (1.0f / 16777216.0f);
    s_dsp_dither_rng = s_dsp_dither_rng * 1664525U + 1013904223U;
    const float b = (float)(s_dsp_dither_rng >> 8) * (1.0f / 16777216.0f);
    return a - b;
}

static inline int16_t float_to_pcm16_rounded(float sample)
{
    if (!isfinite(sample))
        return 0;

    /* Do not dither values that are far below one PCM16 quantization step. */
    if (fabsf(sample) < 1.0e-7f)
        return 0;

    /* One TPDF-LSB peak dither before this PCM16 quantization boundary. */
    const float scaled = clampf_local(
        sample * 32768.0f + dsp_tpdf_dither_lsb(),
        -32768.0f, 32767.0f);
    const int32_t rounded = (int32_t)(
        scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
    return (int16_t)rounded;
}

/* Derive all control-dependent Character coefficients once per PCM block. */
static inline void character_calculate_gain_coeffs(
    float warmth,
    float detail,
    float drive_control,
    float interaction,
    float dynamic_saturation,
    bool drive_enabled,
    character_gain_coeffs_t *out)
{
    const float drive = drive_enabled
        ? (0.90f + 1.90f * drive_control) : 1.0f;

    const float stage_bias_0 = 0.020f + 0.105f * warmth;
    const float stage_bias_1 = 0.010f + 0.065f * warmth + 0.018f * detail;
    const float asymmetry_0 = clampf_local(
        0.62f + 1.35f * stage_bias_0, 0.35f, 0.95f);
    const float asymmetry_1 = clampf_local(
        0.62f + 1.35f * stage_bias_1, 0.35f, 0.95f);

    out->h2_gain[0] = 0.190f * warmth * drive * asymmetry_0 * CHARACTER_HARMONIC_GAIN_COMP;
    out->h2_gain[1] = 0.105f * warmth * drive * asymmetry_1 * CHARACTER_HARMONIC_GAIN_COMP;
    out->h3_gain[0] = 0.0f;
    /*
     * Keep H3 referenced to Stage-2 H2 rather than using a fixed absolute gain.
     * Detail shapes H3 from 0 up to -10 dB relative to H2; the new low-drive
     * profiles keep H3 around -16.5 dB (Nearfield) and -15 dB (Room).
     */
    const float h3_detail_curve = sqrtf(sqrtf(detail));
    out->h3_gain[1] =
        out->h2_gain[1] * 0.31622777f * h3_detail_curve;

    const float diagnostic_drive = drive_enabled ? drive_control : 0.0f;
    const float harmonic_intensity = clampf_local(
        0.65f * warmth + 0.35f * diagnostic_drive, 0.0f, 1.0f);

    out->im_guard_amount = 0.22f * harmonic_intensity;
    /* Larger low-level response; zero remains zero and full-scale remains unity. */
    out->dynamic_scale = CHARACTER_DYNAMIC_SATURATION_SCALE * dynamic_saturation;
    /* Fourfold Stage-1 -> Stage-2 interaction; the downstream scale remains safety-clamped. */
    out->interaction_scale = clampf_local(
        interaction * CHARACTER_HARMONIC_INTERACTION_MULTIPLIER, 0.0f, 1.0f);
}


static inline float db_to_linear(float db)
{
    return powf(10.0f, db / 20.0f);
}

/* Smooth master trim per sample; about an 8 ms time constant at 44.1 kHz. */
static inline float smooth_master_gain(float current, float target)
{
    current += 0.002830453811f * (target - current);
    if (fabsf(target - current) < 1.0e-6f)
        current = target;
    return current;
}

/* Evaluate the cached PEQ+shelf magnitude for one frequency. */
static float biquad_response_db(const biquad_coef_t *c, float freq_hz)
{
    const float w = 2.0f * (float)M_PI * freq_hz / DSP_SAMPLE_RATE_HZ;
    const float c1 = cosf(w);
    const float s1 = sinf(w);
    const float c2 = cosf(2.0f * w);
    const float s2 = sinf(2.0f * w);

    const float nr = c->b0 + c->b1 * c1 + c->b2 * c2;
    const float ni = -c->b1 * s1 - c->b2 * s2;
    const float dr = 1.0f + c->a1 * c1 + c->a2 * c2;
    const float di = -c->a1 * s1 - c->a2 * s2;
    const float den = fmaxf(dr * dr + di * di, 1.0e-20f);
    const float mag2 = (nr * nr + ni * ni) / den;

    return 10.0f * log10f(fmaxf(mag2, 1.0e-12f));
}

/*
 * Conservative digital headroom estimate for Adaptive Sub Bass.
 * Evaluate the PEQ+shelf chain over low-bass and upper-band regions when a preset
 * is rebuilt, not in the real-time sample loop. Only positive boost is
 * returned; cuts do not create extra low-bass compensation.
 */
static void estimate_eq_headroom_db(
    const biquad_coef_t *coefs,
    uint8_t num_stages,
    float *low_peak_db,
    float *high_peak_db)
{
    float low_peak = 0.0f;
    float high_peak = 0.0f;

    for (unsigned i = 0; i < 64U; ++i) {
        const float t = (float)i / 63.0f;
        const float low_hz = 20.0f * powf(250.0f / 20.0f, t);
        const float high_hz = 6000.0f * powf(20000.0f / 6000.0f, t);
        float low_db = 0.0f;
        float high_db = 0.0f;

        for (uint8_t stage = 0; stage < num_stages; ++stage) {
            low_db += biquad_response_db(&coefs[stage], low_hz);
            high_db += biquad_response_db(&coefs[stage], high_hz);
        }

        if (low_db > low_peak)
            low_peak = low_db;
        if (high_db > high_peak)
            high_peak = high_db;
    }

    if (low_peak_db)
        *low_peak_db = low_peak;
    if (high_peak_db)
        *high_peak_db = high_peak;
}


/* ============================================================
 * Generic Biquad
 *
 * Direct Form II Transposed
 * ============================================================ */

static inline float biquad_process_sample(
    float x,
    const biquad_coef_t *c,
    biquad_state_t *s)
{
    float y =
        c->b0 * x +
        s->z1;

    s->z1 =
        c->b1 * x -
        c->a1 * y +
        s->z2;

    s->z2 =
        c->b2 * x -
        c->a2 * y;

    return y;
}


/* ============================================================
 * RBJ Peaking EQ
 * ============================================================ */

static void calc_peaking(float fs,
                         float f0,
                         float gain_db,
                         float q,
                         biquad_coef_t *out)
{
    f0 = clampf_local(f0, 10.0f, fs * 0.49f);
    q  = fmaxf(q, 0.1f);

    const float A =
        powf(10.0f, gain_db / 40.0f);

    const float w0 =
        2.0f * (float)M_PI * f0 / fs;

    const float cw = cosf(w0);
    const float sw = sinf(w0);

    const float alpha =
        sw / (2.0f * q);

    const float b0 =
        1.0f + alpha * A;

    const float b1 =
        -2.0f * cw;

    const float b2 =
        1.0f - alpha * A;

    const float a0 =
        1.0f + alpha / A;

    const float a1 =
        -2.0f * cw;

    const float a2 =
        1.0f - alpha / A;

    out->b0 = b0 / a0;
    out->b1 = b1 / a0;
    out->b2 = b2 / a0;

    out->a1 = a1 / a0;
    out->a2 = a2 / a0;
}


/* ============================================================
 * RBJ High Shelf
 * ============================================================ */

static void calc_high_shelf(float fs,
                            float f0,
                            float gain_db,
                            biquad_coef_t *out)
{
    f0 = clampf_local(
        f0,
        100.0f,
        fs * 0.49f
    );

    const float A =
        powf(10.0f, gain_db / 40.0f);

    const float w0 =
        2.0f * (float)M_PI * f0 / fs;

    const float cw = cosf(w0);
    const float sw = sinf(w0);

    const float S = 1.0f;

    const float alpha =
        sw / 2.0f *
        sqrtf(
            (A + 1.0f / A) *
            (1.0f / S - 1.0f)
            + 2.0f
        );

    const float beta =
        2.0f * sqrtf(A) * alpha;

    const float b0 =
        A * (
            (A + 1.0f)
            + (A - 1.0f) * cw
            + beta
        );

    const float b1 =
        -2.0f * A * (
            (A - 1.0f)
            + (A + 1.0f) * cw
        );

    const float b2 =
        A * (
            (A + 1.0f)
            + (A - 1.0f) * cw
            - beta
        );

    const float a0 =
        (A + 1.0f)
        - (A - 1.0f) * cw
        + beta;

    const float a1 =
        2.0f * (
            (A - 1.0f)
            - (A + 1.0f) * cw
        );

    const float a2 =
        (A + 1.0f)
        - (A - 1.0f) * cw
        - beta;

    out->b0 = b0 / a0;
    out->b1 = b1 / a0;
    out->b2 = b2 / a0;

    out->a1 = a1 / a0;
    out->a2 = a2 / a0;
}


/* ============================================================
 * Butterworth 2nd-order LPF
 * ============================================================ */

static void calc_butterworth_lpf_q(
    float fs,
    float freq,
    float q,
    biquad_coef_t *out)
{
    freq =
        clampf_local(
            freq,
            5.0f,
            fs * 0.45f
        );

    const float w0 =
        2.0f * (float)M_PI * freq / fs;

    const float cw = cosf(w0);
    const float sw = sinf(w0);

    q = fmaxf(q, 0.5f);

    const float alpha =
        sw / (2.0f * q);

    const float b0 =
        (1.0f - cw) * 0.5f;

    const float b1 =
        1.0f - cw;

    const float b2 =
        (1.0f - cw) * 0.5f;

    const float a0 =
        1.0f + alpha;

    const float a1 =
        -2.0f * cw;

    const float a2 =
        1.0f - alpha;

    out->b0 = b0 / a0;
    out->b1 = b1 / a0;
    out->b2 = b2 / a0;

    out->a1 = a1 / a0;
    out->a2 = a2 / a0;
}


/* ============================================================
 * Butterworth 2nd-order HPF
 * ============================================================ */

static void calc_butterworth_hpf_q(
    float fs,
    float freq,
    float q,
    biquad_coef_t *out)
{
    freq =
        clampf_local(
            freq,
            5.0f,
            fs * 0.45f
        );

    const float w0 =
        2.0f * (float)M_PI * freq / fs;

    const float cw = cosf(w0);
    const float sw = sinf(w0);

    q = fmaxf(q, 0.5f);

    const float alpha =
        sw / (2.0f * q);

    const float b0 =
        (1.0f + cw) * 0.5f;

    const float b1 =
        -(1.0f + cw);

    const float b2 =
        (1.0f + cw) * 0.5f;

    const float a0 =
        1.0f + alpha;

    const float a1 =
        -2.0f * cw;

    const float a2 =
        1.0f - alpha;

    out->b0 = b0 / a0;
    out->b1 = b1 / a0;
    out->b2 = b2 / a0;

    out->a1 = a1 / a0;
    out->a2 = a2 / a0;
}


/* ============================================================
 * Fixed subsonic HPF — 4th-order Butterworth
 * ============================================================ */
static void init_subsonic_hpf(void)
{
    calc_butterworth_hpf_q(
        DSP_SAMPLE_RATE_HZ,
        DSP_SUBSONIC_HPF_HZ,
        DSP_SUBSONIC_HPF_Q1,
        &s_subsonic_hpf_coefs[0]
    );
    calc_butterworth_hpf_q(
        DSP_SAMPLE_RATE_HZ,
        DSP_SUBSONIC_HPF_HZ,
        DSP_SUBSONIC_HPF_Q2,
        &s_subsonic_hpf_coefs[1]
    );

    memset(s_subsonic_hpf_state, 0, sizeof(s_subsonic_hpf_state));
}

static inline float subsonic_hpf_process_sample(float x, unsigned channel)
{
    x = biquad_process_sample(
        x, &s_subsonic_hpf_coefs[0],
        &s_subsonic_hpf_state[channel][0]);
    return biquad_process_sample(
        x, &s_subsonic_hpf_coefs[1],
        &s_subsonic_hpf_state[channel][1]);
}


/* ============================================================
 * Analog Character V5.1 Lite — two-stage low-cost ADAA
 * ============================================================

 * Each stage uses a band-limited source and an asymmetric quadratic/cubic
 * transfer. First-order ADAA is evaluated in closed form: no LUT access,
 * logarithm, or per-sample division. A lightweight mean-square detector adds
 * level-dependent harmonic shaping; V4 memory/supply branches are removed.
 *
 * For f(x)=a2*x^2+a3*x^3, the exact first-order ADAA interval averages are:
 *   AA2 = (x^2 + x*p + p^2) / 3
 *   AA3 = (x^3 + x^2*p + x*p^2 + p^3) / 4
 */
#if defined(CONFIG_DSP_CHARACTER_USE_ADAA) && CONFIG_DSP_CHARACTER_USE_ADAA
static inline float character_adaa_even_residual(
    float x, float x2, float x_prev, float x2_prev,
    float mean_square, float mean_square_prev,
    float even_gain)
{
    const float xp = x * x_prev;
    const float ms = 0.5f * (mean_square + mean_square_prev);
    const float aa2 = (x2 + xp + x2_prev) * 0.333333333333f;
    return even_gain * (aa2 - ms);
}

static inline float character_adaa_poly_residual(
    float x, float x2, float x_prev, float x2_prev,
    float mean_square, float mean_square_prev,
    float even_gain, float odd_gain)
{
    /* Reuse the detector's current and previous power. Factoring the cubic
     * ADAA term avoids separately forming aa3, midpoint and 1.5*ms*mid:
     *
     * aa3 - 1.5*ms*mid
     *   = (x + x_prev) * (0.25*(x2 + x2_prev)
     *                     - 0.375*(mean_square + mean_square_prev)).
     *
     * This is algebraically equivalent; only floating-point rounding order differs. */
    const float mean_sum = mean_square + mean_square_prev;
    const float ms = 0.5f * mean_sum;
    float residual = 0.0f;

    if (even_gain != 0.0f) {
        const float xp = x * x_prev;
        const float aa2 = (x2 + xp + x2_prev) * 0.333333333333f;
        residual += even_gain * (aa2 - ms);
    }

    if (odd_gain != 0.0f) {
        const float x_sum = x + x_prev;
        const float aa3_shape =
            (x2 + x2_prev) * 0.25f - mean_sum * 0.375f;
        residual += odd_gain * (x_sum * aa3_shape);
    }

    return residual;
}

#endif /* CONFIG_DSP_CHARACTER_USE_ADAA */

static void calc_bandpass(float fs, float center_hz, float q, biquad_coef_t *out)
{
    const float w0 = 2.0f * (float)M_PI * center_hz / fs;
    const float cw = cosf(w0);
    const float alpha = sinf(w0) / (2.0f * q);
    const float a0 = 1.0f + alpha;

    out->b0 = alpha / a0;
    out->b1 = 0.0f;
    out->b2 = -alpha / a0;
    out->a1 = -2.0f * cw / a0;
    out->a2 = (1.0f - alpha) / a0;
}

static float envelope_alpha(float time_ms)
{
    return 1.0f - expf(-1.0f / (time_ms * 0.001f * DSP_SAMPLE_RATE_HZ));
}

static void rebuild_character_filters(void)
{
    character_filter_coef_t next;
    memset(&next, 0, sizeof(next));

    /* V6.7: controlled harmonic source-band overlap balances body and vocal core.
     * Stage 1 body: 80–450 Hz; Stage 2 vocal core: 250–1400 Hz.
     * Each path remains HPF2 + LPF2; no additional biquad cascade is added. */
    static const float source_hp[CHARACTER_STAGE_COUNT] = { 80.0f, 250.0f };
    static const float source_lp[CHARACTER_STAGE_COUNT] = { 450.0f, 1400.0f };
    static const float mean_square_ms[CHARACTER_STAGE_COUNT] = { 20.0f, 18.0f };

    for (unsigned stage = 0; stage < CHARACTER_STAGE_COUNT; ++stage) {
        calc_butterworth_hpf_q(DSP_SAMPLE_RATE_HZ, source_hp[stage],
                               0.70710678118f, &next.stage[stage].input_hpf);
        calc_butterworth_lpf_q(DSP_SAMPLE_RATE_HZ, source_lp[stage],
                               0.70710678118f, &next.stage[stage].input_lpf);
        next.stage[stage].ms_alpha = 1.0f - expf(
            -1.0f / (mean_square_ms[stage] * 0.001f * DSP_SAMPLE_RATE_HZ));
        next.stage[stage].fast_level_attack_alpha = envelope_alpha(1.5f);
        next.stage[stage].fast_level_release_alpha = envelope_alpha(35.0f);
        next.stage[stage].slow_level_attack_alpha = envelope_alpha(12.0f);
        next.stage[stage].slow_level_release_alpha = envelope_alpha(90.0f);
    }

    /* LR4 residual high-pass: two identical 2nd-order sections (Q=1/sqrt(2)).
     * This is not a 4th-order Butterworth alignment; it matches the 60/180 Hz
     * intermodulation attenuation validated in the host-side simulation. */
    calc_butterworth_hpf_q(DSP_SAMPLE_RATE_HZ, 80.0f,
                           0.70710678118f, &next.residual_hpf[0]);
    calc_butterworth_hpf_q(DSP_SAMPLE_RATE_HZ, 80.0f,
                           0.70710678118f, &next.residual_hpf[1]);

    /* HF refinement: transient A/B plus source-normalized HF Harmonic Presence; no static shelf. */
    calc_bandpass(DSP_SAMPLE_RATE_HZ, 3162.2777f, 1.054f, &next.hf_band_a);
    calc_bandpass(DSP_SAMPLE_RATE_HZ, 7071.0678f, 1.414f, &next.hf_band_b);
    /* Broad 4–10 kHz window follows the 2nd-order products of the 2–5 kHz source. */
    calc_bandpass(DSP_SAMPLE_RATE_HZ, 6324.5553f, 0.80f,
                  &next.hf_air_band);
    next.hf_air_alpha = envelope_alpha(20.0f);
    next.sag_attack_alpha = envelope_alpha(5.0f);
    next.sag_release_alpha = envelope_alpha(150.0f);
    next.hf_fast_attack_alpha = envelope_alpha(1.5f);
    next.hf_fast_release_alpha = envelope_alpha(25.0f);
    next.hf_slow_attack_alpha = envelope_alpha(30.0f);
    next.hf_slow_release_alpha = envelope_alpha(120.0f);
    next.hf_mix_alpha = 1.0f - expf(
        -1.0f / (0.008f * DSP_SAMPLE_RATE_HZ));

    /* Loudness shelves settle in 50 ms. Final volume ramp lives in I2S. */
    next.loudness_gain_alpha = 1.0f - expf(
        -1.0f / (0.050f * DSP_SAMPLE_RATE_HZ));
    next.loudness_low_alpha = 1.0f - expf(
        -2.0f * (float)M_PI * 110.0f / DSP_SAMPLE_RATE_HZ);

    if (s_lock)
        xSemaphoreTake(s_lock, portMAX_DELAY);
    s_character_filters = next;
    if (s_lock)
        xSemaphoreGive(s_lock);
}

static void reset_character_states(void)
{
    memset(&s_character_state, 0, sizeof(s_character_state));
    s_character_state.sag_gain = 1.0f;
    s_character_state.v8_p3_gain = 1.0f;
    s_character_state.h2_density_scale =
        (float)atomic_load_explicit(&s_character_h2_density_x100, memory_order_relaxed) * 0.01f;
    s_character_state.h3_density_scale =
        (float)atomic_load_explicit(&s_character_h3_density_x100, memory_order_relaxed) * 0.01f;
    memset(s_character_residual_hpf, 0, sizeof(s_character_residual_hpf));
    memset(s_character_v8_stage_residual_hpf, 0,
           sizeof(s_character_v8_stage_residual_hpf));
    memset(s_character_v8_stage_order_residual_hpf, 0,
           sizeof(s_character_v8_stage_order_residual_hpf));
    memset(s_character_v8_stage_source_state, 0,
           sizeof(s_character_v8_stage_source_state));
    memset(s_character_v8_inband_state, 0,
           sizeof(s_character_v8_inband_state));
    memset(s_character_v8_inband_harmonic_lpf, 0,
           sizeof(s_character_v8_inband_harmonic_lpf));
    memset(s_character_v8_hf_pre_character_band_a, 0,
           sizeof(s_character_v8_hf_pre_character_band_a));
    memset(s_character_v8_hf_character_component_band_a, 0,
           sizeof(s_character_v8_hf_character_component_band_a));
    s_character_v8_meter_generation_seen = UINT32_MAX;
    memset(&s_character_hf_state, 0, sizeof(s_character_hf_state));
    s_character_active_stage_mask = 0;
}

static void reset_stream_processing_state(void)
{
#if CONFIG_DSP_PEQ_USE_ESP_DSP_AES3 || CONFIG_DSP_PEQ_USE_ESP_DSP
    memset(s_peq_state, 0, sizeof(s_peq_state));
#else
    memset(s_state, 0, sizeof(s_state));
    memset(s_peq_runtime_coefs, 0, sizeof(s_peq_runtime_coefs));
    memset(s_peq_target_coefs, 0, sizeof(s_peq_target_coefs));
    memset(s_peq_coef_steps, 0, sizeof(s_peq_coef_steps));
    s_peq_transition_remaining = 0;
    s_peq_target_num_stages = 0;
    s_peq_runtime_initialized = false;
#endif
    memset(s_subsonic_hpf_state, 0, sizeof(s_subsonic_hpf_state));
    reset_character_states();
    memset(&s_output_state, 0, sizeof(s_output_state));
    s_output_state.bass_gain = 1.0f;
    s_output_state.master_gain = 1.0f;
}

static void set_character_factory(void)
{
    memset(&s_character, 0, sizeof(s_character));
    s_character.mode = DSP_CHARACTER_CUSTOM;
}

static const char *character_switch_text(bool enabled)
{
    return enabled ? "ON" : "OFF";
}

/* Log only control transitions; never called from the real-time audio path. */
static void log_character_switch_changes(
    const char *source,
    bool old_dsp_enabled,
    const dsp_character_t *old_cfg,
    bool new_dsp_enabled,
    const dsp_character_t *new_cfg)
{
    const bool old_character_effective =
        old_dsp_enabled && old_cfg->enabled;
    const bool new_character_effective =
        new_dsp_enabled && new_cfg->enabled;

    if (old_cfg->enabled != new_cfg->enabled ||
        old_character_effective != new_character_effective) {
        ESP_LOGI(TAG,
                 "[%s] Analog Character: requested %s -> %s, effective %s -> %s",
                 source,
                 character_switch_text(old_cfg->enabled),
                 character_switch_text(new_cfg->enabled),
                 character_switch_text(old_character_effective),
                 character_switch_text(new_character_effective));
    }

    const bool old_interaction_effective =
        old_character_effective && old_cfg->harmonic_interaction_enabled;
    const bool new_interaction_effective =
        new_character_effective && new_cfg->harmonic_interaction_enabled;

    if (old_cfg->harmonic_interaction_enabled !=
            new_cfg->harmonic_interaction_enabled ||
        old_interaction_effective != new_interaction_effective) {
        ESP_LOGI(TAG,
                 "[%s] Harmonic Interaction: requested %s -> %s, effective %s -> %s, amount=%.0f%%",
                 source,
                 character_switch_text(old_cfg->harmonic_interaction_enabled),
                 character_switch_text(new_cfg->harmonic_interaction_enabled),
                 character_switch_text(old_interaction_effective),
                 character_switch_text(new_interaction_effective),
                 new_cfg->harmonic_interaction_pct);
    }

    const bool old_dynamic_effective =
        old_character_effective && old_cfg->dynamic_saturation_enabled;
    const bool new_dynamic_effective =
        new_character_effective && new_cfg->dynamic_saturation_enabled;

    if (old_cfg->dynamic_saturation_enabled !=
            new_cfg->dynamic_saturation_enabled ||
        old_dynamic_effective != new_dynamic_effective) {
        ESP_LOGI(TAG,
                 "[%s] Dynamic Saturation: requested %s -> %s, effective %s -> %s, amount=%.0f%%",
                 source,
                 character_switch_text(old_cfg->dynamic_saturation_enabled),
                 character_switch_text(new_cfg->dynamic_saturation_enabled),
                 character_switch_text(old_dynamic_effective),
                 character_switch_text(new_dynamic_effective),
                 new_cfg->dynamic_saturation_pct);
    }
}

static void log_character_switch_boot_state(bool dsp_enabled,
                                            const dsp_character_t *cfg)
{
    const bool character_effective = dsp_enabled && cfg->enabled;

    ESP_LOGI(TAG,
             "[boot/NVS] Analog Character: requested=%s effective=%s",
             character_switch_text(cfg->enabled),
             character_switch_text(character_effective));
    ESP_LOGI(TAG,
             "[boot/NVS] Harmonic Interaction: requested=%s effective=%s amount=%.0f%%",
             character_switch_text(cfg->harmonic_interaction_enabled),
             character_switch_text(character_effective &&
                                   cfg->harmonic_interaction_enabled),
             cfg->harmonic_interaction_pct);
    ESP_LOGI(TAG,
             "[boot/NVS] Dynamic Saturation: requested=%s effective=%s amount=%.0f%%",
             character_switch_text(cfg->dynamic_saturation_enabled),
             character_switch_text(character_effective &&
                                   cfg->dynamic_saturation_enabled),
             cfg->dynamic_saturation_pct);
}

static bool character_config_valid(const dsp_character_t *c)
{
    if (!c || c->mode < DSP_CHARACTER_CUSTOM ||
        c->mode > DSP_CHARACTER_ROOM)
        return false;
    if (!isfinite(c->warmth_pct) || !isfinite(c->detail_pct) ||
        !isfinite(c->drive_pct) || !isfinite(c->softness_pct) ||
        !isfinite(c->air_pct) || !isfinite(c->memory_pct) ||
        !isfinite(c->spectral_pct) ||
        !isfinite(c->harmonic_interaction_pct) ||
        !isfinite(c->dynamic_saturation_pct))
        return false;
    return c->warmth_pct >= 0.0f && c->warmth_pct <= 100.0f &&
           c->detail_pct >= 0.0f && c->detail_pct <= 100.0f &&
           c->drive_pct >= 0.0f && c->drive_pct <= 100.0f &&
           c->softness_pct >= 0.0f && c->softness_pct <= 100.0f &&
           c->air_pct >= 0.0f && c->air_pct <= 100.0f &&
           c->memory_pct >= 0.0f && c->memory_pct <= 100.0f &&
           c->spectral_pct >= 0.0f && c->spectral_pct <= 100.0f &&
           c->harmonic_interaction_pct >= 0.0f &&
           c->harmonic_interaction_pct <= 100.0f &&
           c->dynamic_saturation_pct >= 0.0f &&
           c->dynamic_saturation_pct <= 100.0f;
}

static void character_profile_defaults(dsp_character_mode_t mode,
                                       dsp_character_t *out)
{
    if (!out)
        return;

    memset(out, 0, sizeof(*out));
    out->enabled = true;
    out->mode = mode;

    if (mode == DSP_CHARACTER_NEARFIELD) {
        /* Nearfield / quiet AirPlay level: restrained body with a small harmonic lift. */
        out->warmth_pct = 12.0f;
        out->detail_pct = 5.0f;
        out->drive_pct = 6.0f;
        out->harmonic_interaction_enabled = true;
        out->harmonic_interaction_pct = 5.0f;
        out->dynamic_saturation_enabled = true;
        out->dynamic_saturation_pct = 22.0f;
        out->air_pct = 6.0f;
    } else {
        /* Room / loud AirPlay level: slightly fuller voicing without more Drive. */
        out->warmth_pct = 24.0f;
        out->detail_pct = 10.0f;
        out->drive_pct = 6.0f;
        out->harmonic_interaction_enabled = true;
        out->harmonic_interaction_pct = 10.0f;
        out->dynamic_saturation_enabled = true;
        out->dynamic_saturation_pct = 16.0f;
        out->air_pct = 3.0f;
    }
}

static esp_err_t load_character_from_nvs(nvs_handle_t nvs)
{
    size_t len = 0;
    esp_err_t err = nvs_get_blob(nvs, DSP_NVS_KEY_CHARACTER, NULL, &len);
    if (err != ESP_OK) {
        set_character_factory();
        return ESP_OK;
    }

    if (len == sizeof(dsp_character_blob_t)) {
        dsp_character_blob_t blob;
        size_t read_len = sizeof(blob);
        err = nvs_get_blob(nvs, DSP_NVS_KEY_CHARACTER, &blob, &read_len);
        if (err == ESP_OK && read_len == sizeof(blob) &&
            blob.magic == DSP_CHARACTER_MAGIC &&
            blob.version == DSP_CHARACTER_VERSION &&
            character_config_valid(&blob.character)) {
            s_character = blob.character;
            s_character.softness_pct = 0.0f;
            /* Legacy air_pct storage is now the source-normalized HF Harmonic Presence amount. */
            s_character.memory_pct = 0.0f;
            s_character.spectral_pct = 0.0f;
            return ESP_OK;
        }
    } else if (len == sizeof(dsp_character_v5_legacy_blob_t)) {
        dsp_character_v5_legacy_blob_t old_blob;
        size_t read_len = sizeof(old_blob);
        err = nvs_get_blob(nvs, DSP_NVS_KEY_CHARACTER, &old_blob, &read_len);
        if (err == ESP_OK && read_len == sizeof(old_blob) &&
            old_blob.magic == DSP_CHARACTER_MAGIC && old_blob.version == 2u) {
            memset(&s_character, 0, sizeof(s_character));
            s_character.enabled = old_blob.character.enabled;
            s_character.mode = old_blob.character.mode;
            s_character.warmth_pct = old_blob.character.warmth_pct;
            s_character.detail_pct = old_blob.character.detail_pct;
            s_character.drive_pct = old_blob.character.drive_pct;
            s_character.softness_pct = 0.0f;
            s_character.air_pct = 0.0f;
            s_character.memory_pct = 0.0f;
            s_character.spectral_pct = 0.0f;
            /* V5.1 additions default OFF, preserving the old V5 Lite sound. */
            s_character.harmonic_interaction_enabled = false;
            s_character.harmonic_interaction_pct = 0.0f;
            s_character.dynamic_saturation_enabled = false;
            s_character.dynamic_saturation_pct = 0.0f;

            if (character_config_valid(&s_character)) {
                dsp_character_blob_t migrated = {
                    .magic = DSP_CHARACTER_MAGIC,
                    .version = DSP_CHARACTER_VERSION,
                    .character = s_character
                };
                (void)nvs_set_blob(nvs, DSP_NVS_KEY_CHARACTER,
                                   &migrated, sizeof(migrated));
                ESP_LOGI(TAG, "Character V5 Lite NVS V2 migrated to V5.1 Lite");
                return ESP_OK;
            }
        }
    } else if (len == sizeof(dsp_character_v3_legacy_blob_t)) {
        dsp_character_v3_legacy_blob_t old_blob;
        size_t read_len = sizeof(old_blob);
        err = nvs_get_blob(nvs, DSP_NVS_KEY_CHARACTER, &old_blob, &read_len);
        if (err == ESP_OK && read_len == sizeof(old_blob) &&
            old_blob.magic == DSP_CHARACTER_MAGIC && old_blob.version == 1u) {
            memset(&s_character, 0, sizeof(s_character));
            s_character.enabled = old_blob.character.enabled;
            s_character.mode = old_blob.character.mode;
            s_character.warmth_pct = old_blob.character.warmth_pct;
            s_character.detail_pct = old_blob.character.detail_pct;
            s_character.drive_pct = old_blob.character.drive_pct;
            s_character.softness_pct = 0.0f;
            s_character.air_pct = 0.0f;
            s_character.memory_pct = 0.0f;
            s_character.spectral_pct = 0.0f;
            s_character.harmonic_interaction_enabled = false;
            s_character.harmonic_interaction_pct = 0.0f;
            s_character.dynamic_saturation_enabled = false;
            s_character.dynamic_saturation_pct = 0.0f;
            if (character_config_valid(&s_character)) {
                dsp_character_blob_t migrated = {
                    .magic = DSP_CHARACTER_MAGIC,
                    .version = DSP_CHARACTER_VERSION,
                    .character = s_character
                };
                (void)nvs_set_blob(nvs, DSP_NVS_KEY_CHARACTER,
                                   &migrated, sizeof(migrated));
                ESP_LOGI(TAG, "Character V3 NVS migrated to V5.1 Lite defaults");
                return ESP_OK;
            }
        }
    }

    ESP_LOGW(TAG, "Character NVS invalid/incompatible; using factory defaults");
    set_character_factory();
    return ESP_OK;
}


/* ============================================================
 * Apply preset
 * ============================================================ */

static bool dsp_preset_data_valid(const dsp_preset_t *preset)
{
    if (!preset || !memchr(preset->name, '\0', sizeof(preset->name)) ||
        preset->num_bands > DSP_MAX_BANDS)
        return false;

    if (!isfinite(preset->shelf_freq) ||
        !isfinite(preset->shelf_gain_db) ||
        !isfinite(preset->master_gain_db) ||
        preset->shelf_freq < 1000.0f || preset->shelf_freq > 20000.0f ||
        preset->shelf_gain_db < -12.0f || preset->shelf_gain_db > 12.0f ||
        preset->master_gain_db < -24.0f || preset->master_gain_db > 6.0f)
        return false;

    for (uint8_t i = 0; i < preset->num_bands; ++i) {
        const dsp_band_t *band = &preset->bands[i];
        if (!isfinite(band->freq) || !isfinite(band->gain_db) ||
            !isfinite(band->q) ||
            band->freq < 20.0f || band->freq > 20000.0f ||
            band->gain_db < -12.0f || band->gain_db > 12.0f ||
            band->q < 0.1f || band->q > 10.0f)
            return false;
    }

    return true;
}

static esp_err_t apply_preset_as_active(
    const dsp_preset_t *preset)
{
    if (!dsp_preset_data_valid(preset))
        return ESP_ERR_INVALID_ARG;

    biquad_coef_t new_coefs[DSP_NUM_STAGES];

    uint8_t num_bands =
        preset->num_bands;

    if (num_bands > DSP_MAX_BANDS)
        num_bands = DSP_MAX_BANDS;


    /*
     * PEQ bands.
     */

    for (uint8_t i = 0;
         i < num_bands;
         i++) {

        calc_peaking(
            DSP_SAMPLE_RATE_HZ,
            preset->bands[i].freq,
            preset->bands[i].gain_db,
            preset->bands[i].q,
            &new_coefs[i]
        );
    }


    /*
     * High shelf.
     */

    calc_high_shelf(
        DSP_SAMPLE_RATE_HZ,
        preset->shelf_freq,
        preset->shelf_gain_db,
        &new_coefs[num_bands]
    );


    const uint8_t num_stages =
        num_bands + 1;

    float low_peak_eq_gain_db = 0.0f;
    float high_peak_eq_gain_db = 0.0f;
    estimate_eq_headroom_db(
        new_coefs, num_stages,
        &low_peak_eq_gain_db, &high_peak_eq_gain_db);

    const float master_linear =
        db_to_linear(
            preset->master_gain_db
        );


    /*
     * Swap coefficients quickly.
     * Do not keep mutex during audio processing.
     */

    if (s_lock)
        xSemaphoreTake(
            s_lock,
            portMAX_DELAY
        );

    memcpy(
        s_active_coefs,
        new_coefs,
        sizeof(biquad_coef_t) * num_stages
    );

    s_active_num_stages =
        num_stages;

    s_active_master_linear =
        master_linear;
    s_active_low_peak_eq_gain_db = low_peak_eq_gain_db;
    s_active_high_peak_eq_gain_db = high_peak_eq_gain_db;

    if (s_lock)
        xSemaphoreGive(
            s_lock
        );


    return ESP_OK;
}


/* ============================================================
 * Rebuild active chain
 * ============================================================ */

static esp_err_t rebuild_active_chain(void)
{
    dsp_preset_t preset;

    if (s_lock)
        xSemaphoreTake(
            s_lock,
            portMAX_DELAY
        );

    preset =
        s_presets[s_active];

    if (s_lock)
        xSemaphoreGive(
            s_lock
        );

    return apply_preset_as_active(
        &preset
    );
}


/* ============================================================
 * NVS - Preset
 * ============================================================ */

static esp_err_t load_preset_from_nvs(
    nvs_handle_t nvs,
    dsp_preset_id_t id)
{
    char key[8];

    snprintf(
        key,
        sizeof(key),
        "p%d",
        (int)id
    );

    dsp_preset_blob_t blob;

    size_t len = sizeof(blob);

    esp_err_t err =
        nvs_get_blob(
            nvs,
            key,
            &blob,
            &len
        );

    /* A genuinely missing record gets a factory seed. */
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        s_presets[id] = s_factory_presets[id];
        blob.magic = DSP_PRESET_MAGIC;
        blob.version = DSP_PRESET_VERSION;
        blob.preset = s_factory_presets[id];
        return nvs_set_blob(nvs, key, &blob, sizeof(blob));
    }

    if (err != ESP_OK) {
        s_presets[id] = s_factory_presets[id];
        ESP_LOGW(TAG, "Preset %d NVS read failed (%s); using factory in RAM",
                 (int)id, esp_err_to_name(err));
        return ESP_OK;
    }

    /*
     * Preserve unknown/incompatible blobs instead of overwriting a user's
     * saved data. Factory values are used in RAM until an explicit Save.
     */
    if (len != sizeof(blob) ||
        blob.magic != DSP_PRESET_MAGIC ||
        blob.version != DSP_PRESET_VERSION ||
        !dsp_preset_data_valid(&blob.preset)) {
        s_presets[id] = s_factory_presets[id];
        ESP_LOGW(TAG,
                 "Preset %d NVS blob incompatible/invalid; preserved, factory used in RAM",
                 (int)id);
        return ESP_OK;
    }

    s_presets[id] = blob.preset;
    return ESP_OK;
}


/* ============================================================
 * Init
 * ============================================================ */

esp_err_t dsp_engine_init(void)
{
    if (s_lock)
        return ESP_OK;

    /* Allocate the maximum RAOP PCM frame before playback; never realloc in DSP. */
    if (s_scratch_len < DSP_SCRATCH_MAX_BYTES) {
        uint8_t *new_scratch = malloc(DSP_SCRATCH_MAX_BYTES);
        if (!new_scratch)
            return ESP_ERR_NO_MEM;

        free(s_scratch);
        s_scratch = new_scratch;
        s_scratch_len = DSP_SCRATCH_MAX_BYTES;
    }

    s_lock =
        xSemaphoreCreateMutex();

    if (!s_lock)
        return ESP_ERR_NO_MEM;


    atomic_store_explicit(&s_stream_reset_requested, false, memory_order_relaxed);

    /*
     * Factory defaults.
     *
     * Always start from factory values.
     * NVS will override them below when
     * the saved preset version is valid.
     */

    for (int i = 0;
         i < DSP_NUM_PRESETS;
         i++) {

        s_presets[i] =
            s_factory_presets[i];
    }


    set_character_factory();


    /*
     * Reset PEQ states.
     */

#if CONFIG_DSP_PEQ_USE_ESP_DSP || CONFIG_DSP_PEQ_USE_ESP_DSP_AES3
    memset(s_peq_state, 0, sizeof(s_peq_state));
#else
    memset(s_state, 0, sizeof(s_state));
#endif

    /* Independent output protection, not part of the PEQ/Character bypass. */
    init_subsonic_hpf();

    /*
     * NVS.
     */

    nvs_handle_t nvs;

    esp_err_t err =
        nvs_open(
            DSP_NVS_NAMESPACE,
            NVS_READWRITE,
            &nvs
        );


    if (err == ESP_OK) {

        uint8_t enabled =
            1;


        if (nvs_get_u8(
                nvs,
                DSP_NVS_KEY_ENABLED,
                &enabled
            ) == ESP_OK) {

            s_enabled =
                enabled != 0;
        }


        uint8_t active =
            DSP_PRESET_BEO;


        if (nvs_get_u8(
                nvs,
                DSP_NVS_KEY_ACTIVE,
                &active
            ) == ESP_OK) {

            if (active < DSP_NUM_PRESETS) {

                s_active =
                    (dsp_preset_id_t)active;
            }
        }


        /*
         * Presets.
         *
         * load_preset_from_nvs() checks:
         *
         * 1. NVS exists
         * 2. blob size is correct
         * 3. magic is correct
         * 4. preset version matches
         *
         * If any check fails:
         * current factory preset is written
         * to NVS.
         */

        for (int i = 0;
             i < DSP_NUM_PRESETS;
             i++) {

            load_preset_from_nvs(
                nvs,
                (dsp_preset_id_t)i
            );
        }


        load_character_from_nvs(nvs);


        /*
         * Commit any preset factory migration.
         */

        nvs_commit(nvs);


        nvs_close(nvs);
    }
    else {

        ESP_LOGW(
            TAG,
            "NVS open failed: %s, using factory defaults",
            esp_err_to_name(err)
        );
    }


    /*
     * Build PEQ chain.
     */


    err =
        rebuild_active_chain();

    if (err != ESP_OK)
        return err;


    rebuild_character_filters();
    reset_character_states();
    memset(&s_output_state, 0, sizeof(s_output_state));
    s_output_state.bass_gain = 1.0f;


    ESP_LOGI(
        TAG,
        "DSP init: enabled=%d active=%d",
        s_enabled,
        (int)s_active
    );
    ESP_LOGI(TAG,
             "Subsonic HPF: %.0f Hz, 4th-order Butterworth (24 dB/oct), always ON",
             DSP_SUBSONIC_HPF_HZ);
#if CONFIG_DSP_PEQ_USE_ESP_DSP_AES3
    ESP_LOGI(TAG, "PEQ backend: ESP-DSP dual-mono block biquad (AES3 eligible)");
#elif CONFIG_DSP_PEQ_USE_ESP_DSP
    ESP_LOGI(TAG, "PEQ backend: ESP-DSP interleaved stereo block biquad");
#else
    ESP_LOGI(TAG, "PEQ backend: native transposed DF-II");
#endif


    ESP_LOGI(
        TAG,
        "Character V5.1 Lite: enabled=%d mode=%d W=%.0f D=%.0f Drive=%.0f stages=2",
        s_character.enabled, (int)s_character.mode,
        s_character.warmth_pct, s_character.detail_pct,
        s_character.drive_pct
    );

    log_character_switch_boot_state(s_enabled, &s_character);


    return ESP_OK;
}

/* ============================================================
 * DSP enabled
 * ============================================================ */

esp_err_t dsp_engine_set_enabled(
    bool enabled)
{
    if (!s_lock)
        return ESP_ERR_INVALID_STATE;


    bool previous_enabled;
    dsp_character_t character_snapshot;

    xSemaphoreTake(
        s_lock,
        portMAX_DELAY
    );

    previous_enabled = s_enabled;
    character_snapshot = s_character;
    s_enabled = enabled;

    xSemaphoreGive(
        s_lock
    );

    log_character_switch_changes(
        "DSP/master",
        previous_enabled, &character_snapshot,
        enabled, &character_snapshot);


    /*
     * Preserve original behavior:
     * enabled state is saved immediately.
     */

    nvs_handle_t nvs;

    esp_err_t err =
        nvs_open(
            DSP_NVS_NAMESPACE,
            NVS_READWRITE,
            &nvs
        );

    if (err != ESP_OK)
        return err;


    err =
        nvs_set_u8(
            nvs,
            DSP_NVS_KEY_ENABLED,
            enabled ? 1 : 0
        );


    if (err == ESP_OK)
        err =
            nvs_commit(nvs);


    nvs_close(nvs);

    return err;
}

bool dsp_engine_get_enabled(void)
{
    bool enabled;


    if (!s_lock)
        return true;


    xSemaphoreTake(
        s_lock,
        portMAX_DELAY
    );

    enabled =
        s_enabled;

    xSemaphoreGive(
        s_lock
    );


    return enabled;
}


/* ============================================================
 * AirPlay volume reference + Adaptive Sub Bass
 * Actual volume gain is applied after Stereo Spatial in i2s_output.
 * ============================================================ */

esp_err_t dsp_engine_set_output_volume(float volume)
{
    if (!isfinite(volume))
        return ESP_ERR_INVALID_ARG;

    volume = clampf_local(volume, 0.0f, 1.0f);
    const uint32_t q = (uint32_t)(volume * 1000000.0f + 0.5f);
    atomic_store_explicit(&s_output_volume_q, q, memory_order_release);
    return ESP_OK;
}

float dsp_engine_get_output_volume(void)
{
    return (float)atomic_load_explicit(
        &s_output_volume_q, memory_order_acquire) * 0.000001f;
}

esp_err_t dsp_engine_set_dynamic_loudness(bool enabled)
{
    const bool previous = atomic_exchange_explicit(
        &s_dynamic_loudness_enabled, enabled, memory_order_acq_rel);
    if (previous != enabled) {
        ESP_LOGI(TAG, "Adaptive Sub Bass: %s", enabled ? "ON" : "OFF");
    }
    return ESP_OK;
}

bool dsp_engine_get_dynamic_loudness(void)
{
    return atomic_load_explicit(
        &s_dynamic_loudness_enabled, memory_order_acquire);
}

esp_err_t dsp_engine_set_dynamic_bass_max_db(uint8_t max_db)
{
    if (max_db > 5U)
        return ESP_ERR_INVALID_ARG;

    atomic_store_explicit(&s_dynamic_bass_max_db, max_db, memory_order_release);
    return ESP_OK;
}

uint8_t dsp_engine_get_dynamic_bass_max_db(void)
{
    return (uint8_t)atomic_load_explicit(
        &s_dynamic_bass_max_db, memory_order_acquire);
}

esp_err_t dsp_engine_set_dynamic_loudness_calibration(
    uint8_t reference_spl_db, float reference_gain)
{
    if ((reference_spl_db != 0U &&
         (reference_spl_db < 35U || reference_spl_db > 80U)) ||
        !isfinite(reference_gain) ||
        reference_gain < 0.001f || reference_gain > 2.0f) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint32_t gain_q =
        (uint32_t)(reference_gain * 1000000.0f + 0.5f);
    atomic_store_explicit(
        &s_dynamic_reference_gain_q, gain_q, memory_order_release);
    atomic_store_explicit(
        &s_dynamic_reference_spl_db, reference_spl_db, memory_order_release);
    return ESP_OK;
}

void dsp_engine_get_dynamic_loudness_calibration(
    uint8_t *reference_spl_db, float *reference_gain)
{
    if (reference_spl_db) {
        *reference_spl_db = (uint8_t)atomic_load_explicit(
            &s_dynamic_reference_spl_db, memory_order_acquire);
    }
    if (reference_gain) {
        *reference_gain = (float)atomic_load_explicit(
            &s_dynamic_reference_gain_q, memory_order_acquire) * 0.000001f;
    }
}


/* ============================================================
 * Active preset
 * ============================================================ */

esp_err_t dsp_engine_select_preset(
    dsp_preset_id_t id)
{
    if (id < 0 ||
        id >= DSP_NUM_PRESETS) {

        return ESP_ERR_INVALID_ARG;
    }


    if (!s_lock)
        return ESP_ERR_INVALID_STATE;


    xSemaphoreTake(
        s_lock,
        portMAX_DELAY
    );

    s_active =
        id;

    xSemaphoreGive(
        s_lock
    );


    esp_err_t err =
        rebuild_active_chain();

    if (err != ESP_OK)
        return err;


    /*
     * Preserve original behavior:
     * selecting a preset immediately persists it.
     */

    nvs_handle_t nvs;

    err =
        nvs_open(
            DSP_NVS_NAMESPACE,
            NVS_READWRITE,
            &nvs
        );

    if (err != ESP_OK)
        return err;


    err =
        nvs_set_u8(
            nvs,
            DSP_NVS_KEY_ACTIVE,
            (uint8_t)id
        );


    if (err == ESP_OK)
        err =
            nvs_commit(nvs);


    nvs_close(nvs);

    return err;
}


dsp_preset_id_t dsp_engine_get_active_preset(void)
{
    dsp_preset_id_t id;


    if (!s_lock)
        return DSP_PRESET_BEO;


    xSemaphoreTake(
        s_lock,
        portMAX_DELAY
    );

    id =
        s_active;

    xSemaphoreGive(
        s_lock
    );


    return id;
}


/* ============================================================
 * Compatibility wrappers
 * ============================================================ */

esp_err_t dsp_engine_set_active(
    dsp_preset_id_t id)
{
    return dsp_engine_select_preset(id);
}


dsp_preset_id_t dsp_engine_get_active(void)
{
    return dsp_engine_get_active_preset();
}


esp_err_t dsp_engine_save_active(void)
{
    dsp_preset_id_t id =
        dsp_engine_get_active_preset();

    return dsp_engine_save_preset(id);
}


/* ============================================================
 * Set band
 * ============================================================ */

esp_err_t dsp_engine_set_band(
    dsp_preset_id_t id,
    uint8_t band_idx,
    float freq,
    float gain_db,
    float q)
{
    if (id < 0 ||
        id >= DSP_NUM_PRESETS ||
        !isfinite(freq) || !isfinite(gain_db) || !isfinite(q)) {

        return ESP_ERR_INVALID_ARG;
    }


    if (band_idx >= DSP_MAX_BANDS)
        return ESP_ERR_INVALID_ARG;


    if (!s_lock)
        return ESP_ERR_INVALID_STATE;


    xSemaphoreTake(
        s_lock,
        portMAX_DELAY
    );


    if (band_idx >=
        s_presets[id].num_bands) {

        xSemaphoreGive(
            s_lock
        );

        return ESP_ERR_INVALID_ARG;
    }


    s_presets[id].bands[band_idx].freq =
        clampf_local(
            freq,
            20.0f,
            20000.0f
        );


    s_presets[id].bands[band_idx].gain_db =
        clampf_local(
            gain_db,
            -12.0f,
            12.0f
        );


    s_presets[id].bands[band_idx].q =
        clampf_local(
            q,
            0.1f,
            10.0f
        );


    const bool active =
        (id == s_active);


    xSemaphoreGive(
        s_lock
    );


    /*
     * Rebuild only if editing active preset.
     */

    if (active)
        return rebuild_active_chain();


    return ESP_OK;
}


/* ============================================================
 * Set shelf
 * ============================================================ */

esp_err_t dsp_engine_set_shelf(
    dsp_preset_id_t id,
    float freq,
    float gain_db)
{
    if (id < 0 ||
        id >= DSP_NUM_PRESETS ||
        !isfinite(freq) || !isfinite(gain_db)) {

        return ESP_ERR_INVALID_ARG;
    }


    if (!s_lock)
        return ESP_ERR_INVALID_STATE;


    xSemaphoreTake(
        s_lock,
        portMAX_DELAY
    );


    s_presets[id].shelf_freq =
        clampf_local(
            freq,
            1000.0f,
            20000.0f
        );


    s_presets[id].shelf_gain_db =
        clampf_local(
            gain_db,
            -12.0f,
            12.0f
        );


    const bool active =
        (id == s_active);


    xSemaphoreGive(
        s_lock
    );


    if (active)
        return rebuild_active_chain();


    return ESP_OK;
}


/* ============================================================
 * Set master
 * ============================================================ */

esp_err_t dsp_engine_set_master(
    dsp_preset_id_t id,
    float gain_db)
{
    if (id < 0 ||
        id >= DSP_NUM_PRESETS ||
        !isfinite(gain_db)) {

        return ESP_ERR_INVALID_ARG;
    }


    if (!s_lock)
        return ESP_ERR_INVALID_STATE;


    xSemaphoreTake(
        s_lock,
        portMAX_DELAY
    );


    s_presets[id].master_gain_db =
        clampf_local(
            gain_db,
            -24.0f,
            6.0f
        );


    const bool active =
        (id == s_active);


    xSemaphoreGive(
        s_lock
    );


    if (active)
        return rebuild_active_chain();


    return ESP_OK;
}


/* ============================================================
 * Get preset
 * ============================================================ */

esp_err_t dsp_engine_get_preset(
    dsp_preset_id_t id,
    dsp_preset_t *out)
{
    if (!out)
        return ESP_ERR_INVALID_ARG;


    if (id < 0 ||
        id >= DSP_NUM_PRESETS) {

        return ESP_ERR_INVALID_ARG;
    }


    if (!s_lock)
        return ESP_ERR_INVALID_STATE;


    xSemaphoreTake(
        s_lock,
        portMAX_DELAY
    );

    *out =
        s_presets[id];

    xSemaphoreGive(
        s_lock
    );


    return ESP_OK;
}


/* ============================================================
 * Preset name
 * ============================================================ */

const char *dsp_engine_preset_name(
    dsp_preset_id_t id)
{
    if (id < 0 ||
        id >= DSP_NUM_PRESETS) {

        return "UNKNOWN";
    }


    return s_presets[id].name;
}


/* ============================================================
 * Save preset
 * ============================================================ */

esp_err_t dsp_engine_save_preset(
    dsp_preset_id_t id)
{
    if (id < 0 ||
        id >= DSP_NUM_PRESETS) {

        return ESP_ERR_INVALID_ARG;
    }


    if (!s_lock)
        return ESP_ERR_INVALID_STATE;


    dsp_preset_t preset;


    xSemaphoreTake(
        s_lock,
        portMAX_DELAY
    );

    preset =
        s_presets[id];

    xSemaphoreGive(
        s_lock
    );


    dsp_preset_blob_t blob;

    blob.magic =
        DSP_PRESET_MAGIC;

    blob.version =
        DSP_PRESET_VERSION;

    blob.preset =
        preset;


    char key[8];

    snprintf(
        key,
        sizeof(key),
        "p%d",
        (int)id
    );


    nvs_handle_t nvs;

    esp_err_t err =
        nvs_open(
            DSP_NVS_NAMESPACE,
            NVS_READWRITE,
            &nvs
        );

    if (err != ESP_OK)
        return err;


    err =
        nvs_set_blob(
            nvs,
            key,
            &blob,
            sizeof(blob)
        );


    if (err == ESP_OK)
        err =
            nvs_commit(nvs);


    nvs_close(nvs);

    return err;
}


/* ============================================================
 * Reset preset
 * ============================================================ */

esp_err_t dsp_engine_reset_preset(
    dsp_preset_id_t id)
{
    if (id < 0 ||
        id >= DSP_NUM_PRESETS) {

        return ESP_ERR_INVALID_ARG;
    }


    if (!s_lock)
        return ESP_ERR_INVALID_STATE;


    xSemaphoreTake(
        s_lock,
        portMAX_DELAY
    );


    s_presets[id] =
        s_factory_presets[id];


    const bool active =
        (id == s_active);


    xSemaphoreGive(
        s_lock
    );


    if (active) {

        esp_err_t err =
            rebuild_active_chain();

        if (err != ESP_OK)
            return err;
    }


    /*
     * Only reset this preset.
     * Analog Character settings are intentionally untouched.
     */

    return dsp_engine_save_preset(id);
}


/* ============================================================
 * Analog Character API / persistence
 * ============================================================ */

esp_err_t dsp_engine_set_character(const dsp_character_t *config)
{
    if (!s_lock)
        return ESP_ERR_INVALID_STATE;
    if (!character_config_valid(config))
        return ESP_ERR_INVALID_ARG;

    dsp_character_t next = *config;
    /* Retain the reserved V4 layout fields; the legacy air_pct slot stores HF Presence. */
    next.softness_pct = 0.0f;
    /* air_pct remains the backward-compatible NVS slot for HF Harmonic Presence. */
    next.memory_pct = 0.0f;
    next.spectral_pct = 0.0f;

    dsp_character_t previous;
    bool dsp_enabled;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    previous = s_character;
    dsp_enabled = s_enabled;
    s_character = next;
    xSemaphoreGive(s_lock);

    log_character_switch_changes(
        "API/Character",
        dsp_enabled, &previous,
        dsp_enabled, &next);

    return ESP_OK;
}

esp_err_t dsp_engine_get_character(dsp_character_t *out)
{
    if (!out)
        return ESP_ERR_INVALID_ARG;
    if (!s_lock)
        return ESP_ERR_INVALID_STATE;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_character;
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t dsp_engine_set_character_profile(dsp_character_mode_t mode)
{
    if (mode != DSP_CHARACTER_NEARFIELD && mode != DSP_CHARACTER_ROOM)
        return ESP_ERR_INVALID_ARG;

    dsp_character_t next;
    character_profile_defaults(mode, &next);
    return dsp_engine_set_character(&next);
}

esp_err_t dsp_engine_save_character(void)
{
    if (!s_lock)
        return ESP_ERR_INVALID_STATE;

    dsp_character_blob_t blob;
    memset(&blob, 0, sizeof(blob));

    xSemaphoreTake(s_lock, portMAX_DELAY);
    blob.character = s_character;
    xSemaphoreGive(s_lock);

    blob.magic = DSP_CHARACTER_MAGIC;
    blob.version = DSP_CHARACTER_VERSION;

    nvs_handle_t nvs;
    esp_err_t err = nvs_open(DSP_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err != ESP_OK)
        return err;

    err = nvs_set_blob(nvs, DSP_NVS_KEY_CHARACTER, &blob, sizeof(blob));
    if (err == ESP_OK)
        err = nvs_commit(nvs);

    nvs_close(nvs);
    return err;
}


/* ============================================================
 * Optional HF refinement controls (persisted per preset by dsp_api)
 * ============================================================ */

esp_err_t dsp_engine_set_character_hf(
    bool a_enabled, bool b_enabled, uint8_t a_strength_pct, uint8_t b_strength_pct)
{
    if (a_strength_pct > 100U || b_strength_pct > 100U)
        return ESP_ERR_INVALID_ARG;

    const bool old_a = atomic_exchange_explicit(
        &s_character_hf_a_enabled, a_enabled, memory_order_acq_rel);
    const bool old_b = atomic_exchange_explicit(
        &s_character_hf_b_enabled, b_enabled, memory_order_acq_rel);
    const uint32_t old_a_strength = atomic_exchange_explicit(
        &s_character_hf_a_strength_pct, a_strength_pct, memory_order_acq_rel);
    const uint32_t old_b_strength = atomic_exchange_explicit(
        &s_character_hf_b_strength_pct, b_strength_pct, memory_order_acq_rel);

    if (old_a != a_enabled || old_a_strength != a_strength_pct) {
        ESP_LOGI(TAG, "Character HF A: %s strength=%u%% (max transient lift 0.8 dB)",
                 a_enabled ? "ON" : "OFF", (unsigned)a_strength_pct);
    }
    if (old_b != b_enabled || old_b_strength != b_strength_pct) {
        ESP_LOGI(TAG, "Character HF B: %s strength=%u%% (max transient lift 0.5 dB)",
                 b_enabled ? "ON" : "OFF", (unsigned)b_strength_pct);
    }
    return ESP_OK;
}

esp_err_t dsp_engine_get_character_hf(
    bool *a_enabled, bool *b_enabled, uint8_t *a_strength_pct, uint8_t *b_strength_pct)
{
    if (!a_enabled || !b_enabled || !a_strength_pct || !b_strength_pct)
        return ESP_ERR_INVALID_ARG;
    *a_enabled = atomic_load_explicit(&s_character_hf_a_enabled, memory_order_acquire);
    *b_enabled = atomic_load_explicit(&s_character_hf_b_enabled, memory_order_acquire);
    *a_strength_pct = (uint8_t)atomic_load_explicit(
        &s_character_hf_a_strength_pct, memory_order_acquire);
    *b_strength_pct = (uint8_t)atomic_load_explicit(
        &s_character_hf_b_strength_pct, memory_order_acquire);
    return ESP_OK;
}

esp_err_t dsp_engine_set_character_hf_v2(const dsp_character_hf_v2_t *config)
{
    if (!config)
        return ESP_ERR_INVALID_ARG;

    atomic_store_explicit(&s_character_hf_v2_soft_decision,
                          config->soft_decision_enabled, memory_order_release);
    atomic_store_explicit(&s_character_hf_v2_stereo_link,
                          config->stereo_link_enabled, memory_order_release);
    atomic_store_explicit(&s_character_hf_v2_spectral_flux,
                          config->spectral_flux_enabled, memory_order_release);
    ESP_LOGI(TAG, "Character HF V2: soft=%u stereo_link=%u block_flux=%u",
             config->soft_decision_enabled ? 1U : 0U,
             config->stereo_link_enabled ? 1U : 0U,
             config->spectral_flux_enabled ? 1U : 0U);
    return ESP_OK;
}

esp_err_t dsp_engine_get_character_hf_v2(dsp_character_hf_v2_t *out)
{
    if (!out)
        return ESP_ERR_INVALID_ARG;
    out->soft_decision_enabled = atomic_load_explicit(
        &s_character_hf_v2_soft_decision, memory_order_acquire);
    out->stereo_link_enabled = atomic_load_explicit(
        &s_character_hf_v2_stereo_link, memory_order_acquire);
    out->spectral_flux_enabled = atomic_load_explicit(
        &s_character_hf_v2_spectral_flux, memory_order_acquire);
    return ESP_OK;
}


/* ============================================================
 * Legacy A/B mask compatibility; all stages/features are fixed ON, timing is runtime-only
 * ============================================================ */

esp_err_t dsp_engine_set_character_diagnostics(uint8_t stage_mask,
                                               uint8_t feature_mask)
{
    /* Compatibility only: bypass masks are retired and can never disable
     * a Character stage or Warmth/Detail/Drive feature. */
    (void)stage_mask;
    (void)feature_mask;

    /* Preserve the legacy API's clean measurement-window behavior. */
    atomic_store_explicit(&s_character_diag_blocks, 0, memory_order_relaxed);
    for (unsigned stage = 0; stage < DSP_CHARACTER_DIAG_SLOTS; ++stage) {
        atomic_store_explicit(
            &s_character_diag_stage_total_us[stage], 0, memory_order_relaxed);
        atomic_store_explicit(
            &s_character_diag_stage_max_us[stage], 0, memory_order_relaxed);
    }

    return ESP_OK;
}

esp_err_t dsp_engine_set_character_timing_enabled(bool enabled)
{
#if !CONFIG_DSP_CHARACTER_PROFILE
    if (enabled)
        return ESP_ERR_NOT_SUPPORTED;
#endif

    /* Stop first, clear stale samples, then enable a clean measurement window. */
    atomic_store_explicit(&s_character_timing_enabled, false, memory_order_release);
    atomic_store_explicit(&s_character_diag_blocks, 0, memory_order_relaxed);
    for (unsigned stage = 0; stage < DSP_CHARACTER_DIAG_SLOTS; ++stage) {
        atomic_store_explicit(
            &s_character_diag_stage_total_us[stage], 0, memory_order_relaxed);
        atomic_store_explicit(
            &s_character_diag_stage_max_us[stage], 0, memory_order_relaxed);
    }
    atomic_store_explicit(&s_character_timing_enabled, enabled, memory_order_release);
    return ESP_OK;
}

bool dsp_engine_get_character_timing_enabled(void)
{
#if CONFIG_DSP_CHARACTER_PROFILE
    return atomic_load_explicit(&s_character_timing_enabled, memory_order_acquire);
#else
    return false;
#endif
}

void dsp_engine_request_stream_reset(void)
{
    atomic_store_explicit(
        &s_stream_reset_requested, true, memory_order_release);
}

esp_err_t dsp_engine_get_character_diagnostic_masks(uint8_t *stage_mask,
                                                     uint8_t *feature_mask)
{
    if (!stage_mask || !feature_mask)
        return ESP_ERR_INVALID_ARG;

    *stage_mask = (uint8_t)DSP_CHARACTER_STAGE_MASK_ALL;
    *feature_mask = (uint8_t)DSP_CHARACTER_FEATURE_MASK_ALL;
    return ESP_OK;
}

static uint32_t character_v8_metric_to_q(float value)
{
    if (!isfinite(value) || value <= 0.0f)
        return 0U;
    /* Fixed-point telemetry has room for values up to 16.0 (1600%). */
    if (value > 16.0f)
        value = 16.0f;
    return (uint32_t)(value * CHARACTER_V8_METRIC_SCALE + 0.5f);
}

esp_err_t dsp_engine_set_character_v8_config(
    const dsp_character_v8_config_t *config)
{
    if (!config || config->p1_strength_pct > 100U ||
        config->p2_strength_pct > 100U ||
        config->p3_budget_pct < 5U || config->p3_budget_pct > 80U ||
        config->p3_max_reduction_pct > 50U) {
        return ESP_ERR_INVALID_ARG;
    }

    atomic_store_explicit(&s_character_v8_p1_strength_pct,
                          config->p1_strength_pct, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_p2_strength_pct,
                          config->p2_strength_pct, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_p3_budget_pct,
                          config->p3_budget_pct, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_p3_max_reduction_pct,
                          config->p3_max_reduction_pct, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_p1_enabled,
                          config->p1_enabled, memory_order_release);
    atomic_store_explicit(&s_character_v8_p2_enabled,
                          config->p2_enabled, memory_order_release);
    atomic_store_explicit(&s_character_v8_p3_enabled,
                          config->p3_enabled, memory_order_release);
    return ESP_OK;
}

esp_err_t dsp_engine_get_character_v8_config(
    dsp_character_v8_config_t *out)
{
    if (!out)
        return ESP_ERR_INVALID_ARG;

    out->p1_enabled = atomic_load_explicit(
        &s_character_v8_p1_enabled, memory_order_acquire);
    out->p1_strength_pct = (uint8_t)atomic_load_explicit(
        &s_character_v8_p1_strength_pct, memory_order_relaxed);
    out->p2_enabled = atomic_load_explicit(
        &s_character_v8_p2_enabled, memory_order_acquire);
    out->p2_strength_pct = (uint8_t)atomic_load_explicit(
        &s_character_v8_p2_strength_pct, memory_order_relaxed);
    out->p3_enabled = atomic_load_explicit(
        &s_character_v8_p3_enabled, memory_order_acquire);
    out->p3_budget_pct = (uint8_t)atomic_load_explicit(
        &s_character_v8_p3_budget_pct, memory_order_relaxed);
    out->p3_max_reduction_pct = (uint8_t)atomic_load_explicit(
        &s_character_v8_p3_max_reduction_pct, memory_order_relaxed);
    return ESP_OK;
}

static bool character_density_value_valid(uint16_t value)
{
    return value == 100U || value == 200U ||
           value == 300U || value == 400U;
}

esp_err_t dsp_engine_set_character_density(
    const dsp_character_density_t *config)
{
    if (!config ||
        !character_density_value_valid(config->h2_density_x100) ||
        !character_density_value_valid(config->h3_density_x100))
        return ESP_ERR_INVALID_ARG;

    /* Diagnostic override only: these runtime atomics are deliberately not saved. */
    atomic_store_explicit(&s_character_h2_density_x100,
                          config->h2_density_x100, memory_order_release);
    atomic_store_explicit(&s_character_h3_density_x100,
                          config->h3_density_x100, memory_order_release);
    return ESP_OK;
}

esp_err_t dsp_engine_get_character_density(dsp_character_density_t *out)
{
    if (!out)
        return ESP_ERR_INVALID_ARG;
    out->h2_density_x100 = (uint16_t)atomic_load_explicit(
        &s_character_h2_density_x100, memory_order_acquire);
    out->h3_density_x100 = (uint16_t)atomic_load_explicit(
        &s_character_h3_density_x100, memory_order_acquire);
    return ESP_OK;
}

esp_err_t dsp_engine_set_character_v8_p3_meter(bool enabled)
{
    /* Clear the previous measurement window before publishing the new state. */
    atomic_store_explicit(&s_character_v8_p3_meter_blocks, 0U,
                          memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_p3_dry_rms_q, 0U,
                          memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_p3_harmonic_rms_q, 0U,
                          memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_p3_ratio_q, 0U,
                          memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_stage1_source_rms_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_stage1_rms_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_stage1_h2_rms_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_stage1_h3_rms_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_stage1_ratio_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_stage2_source_rms_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_stage2_rms_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_stage2_h2_rms_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_stage2_h3_rms_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_stage2_ratio_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_hf_pre_character_source_rms_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_hf_character_component_rms_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_hf_character_to_pre_ratio_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_hf_post_to_pre_ratio_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_hf_air_source_rms_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_hf_air_rms_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_hf_air_ratio_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_inband_dry_rms_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_inband_harmonic_rms_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_inband_ratio_q, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_p3_meter_enabled, enabled,
                          memory_order_release);
    atomic_fetch_add_explicit(&s_character_v8_meter_generation, 1U,
                              memory_order_release);
    return ESP_OK;
}

esp_err_t dsp_engine_get_character_v8_p3_metrics(
    dsp_character_v8_p3_metrics_t *out)
{
    if (!out)
        return ESP_ERR_INVALID_ARG;

    out->enabled = atomic_load_explicit(
        &s_character_v8_p3_meter_enabled, memory_order_acquire);
    out->blocks = atomic_load_explicit(
        &s_character_v8_p3_meter_blocks, memory_order_relaxed);
    out->dry_rms = (float)atomic_load_explicit(
        &s_character_v8_p3_dry_rms_q, memory_order_relaxed) /
        CHARACTER_V8_METRIC_SCALE;
    out->harmonic_rms = (float)atomic_load_explicit(
        &s_character_v8_p3_harmonic_rms_q, memory_order_relaxed) /
        CHARACTER_V8_METRIC_SCALE;
    out->harmonic_to_dry_pct = (float)atomic_load_explicit(
        &s_character_v8_p3_ratio_q, memory_order_relaxed) *
        (100.0f / CHARACTER_V8_METRIC_SCALE);
    out->stage1_source_rms = (float)atomic_load_explicit(
        &s_character_v8_stage1_source_rms_q, memory_order_relaxed) / CHARACTER_V8_METRIC_SCALE;
    out->stage1_harmonic_rms = (float)atomic_load_explicit(
        &s_character_v8_stage1_rms_q, memory_order_relaxed) / CHARACTER_V8_METRIC_SCALE;
    out->stage1_h2_component_rms = (float)atomic_load_explicit(
        &s_character_v8_stage1_h2_rms_q, memory_order_relaxed) / CHARACTER_V8_METRIC_SCALE;
    out->stage1_h3_component_rms = (float)atomic_load_explicit(
        &s_character_v8_stage1_h3_rms_q, memory_order_relaxed) / CHARACTER_V8_METRIC_SCALE;
    out->stage1_to_band_pct = (float)atomic_load_explicit(
        &s_character_v8_stage1_ratio_q, memory_order_relaxed) *
        (100.0f / CHARACTER_V8_METRIC_SCALE);
    out->stage2_source_rms = (float)atomic_load_explicit(
        &s_character_v8_stage2_source_rms_q, memory_order_relaxed) / CHARACTER_V8_METRIC_SCALE;
    out->stage2_harmonic_rms = (float)atomic_load_explicit(
        &s_character_v8_stage2_rms_q, memory_order_relaxed) / CHARACTER_V8_METRIC_SCALE;
    out->stage2_h2_component_rms = (float)atomic_load_explicit(
        &s_character_v8_stage2_h2_rms_q, memory_order_relaxed) / CHARACTER_V8_METRIC_SCALE;
    out->stage2_h3_component_rms = (float)atomic_load_explicit(
        &s_character_v8_stage2_h3_rms_q, memory_order_relaxed) / CHARACTER_V8_METRIC_SCALE;
    out->stage2_to_band_pct = (float)atomic_load_explicit(
        &s_character_v8_stage2_ratio_q, memory_order_relaxed) *
        (100.0f / CHARACTER_V8_METRIC_SCALE);
    out->hf_air_pre_character_source_rms = (float)atomic_load_explicit(
        &s_character_v8_hf_pre_character_source_rms_q, memory_order_relaxed) / CHARACTER_V8_METRIC_SCALE;
    out->hf_air_character_component_rms = (float)atomic_load_explicit(
        &s_character_v8_hf_character_component_rms_q, memory_order_relaxed) / CHARACTER_V8_METRIC_SCALE;
    out->hf_air_character_to_pre_pct = (float)atomic_load_explicit(
        &s_character_v8_hf_character_to_pre_ratio_q, memory_order_relaxed) *
        (100.0f / CHARACTER_V8_METRIC_SCALE);
    out->hf_air_post_to_pre_pct = (float)atomic_load_explicit(
        &s_character_v8_hf_post_to_pre_ratio_q, memory_order_relaxed) *
        (100.0f / CHARACTER_V8_METRIC_SCALE);
    out->hf_air_source_rms = (float)atomic_load_explicit(
        &s_character_v8_hf_air_source_rms_q, memory_order_relaxed) / CHARACTER_V8_METRIC_SCALE;
    out->hf_air_harmonic_rms = (float)atomic_load_explicit(
        &s_character_v8_hf_air_rms_q, memory_order_relaxed) / CHARACTER_V8_METRIC_SCALE;
    out->hf_air_to_band_pct = (float)atomic_load_explicit(
        &s_character_v8_hf_air_ratio_q, memory_order_relaxed) *
        (100.0f / CHARACTER_V8_METRIC_SCALE);
    out->inband_dry_rms = (float)atomic_load_explicit(
        &s_character_v8_inband_dry_rms_q, memory_order_relaxed) / CHARACTER_V8_METRIC_SCALE;
    out->inband_harmonic_rms = (float)atomic_load_explicit(
        &s_character_v8_inband_harmonic_rms_q, memory_order_relaxed) / CHARACTER_V8_METRIC_SCALE;
    out->inband_harmonic_to_dry_pct = (float)atomic_load_explicit(
        &s_character_v8_inband_ratio_q, memory_order_relaxed) *
        (100.0f / CHARACTER_V8_METRIC_SCALE);
    out->p1_activity_pct = (float)atomic_load_explicit(
        &s_character_v8_p1_activity_q, memory_order_relaxed) * 0.1f;
    out->p2_activity_pct = (float)atomic_load_explicit(
        &s_character_v8_p2_activity_q, memory_order_relaxed) * 0.1f;
    out->p12_h2_reduction_pct = (float)atomic_load_explicit(
        &s_character_v8_p12_h2_cut_q, memory_order_relaxed) * 0.1f;
    out->p12_h3_reduction_pct = (float)atomic_load_explicit(
        &s_character_v8_p12_h3_cut_q, memory_order_relaxed) * 0.1f;
    out->p3_applied_reduction_pct = (float)atomic_load_explicit(
        &s_character_v8_p3_reduction_q, memory_order_relaxed) * 0.1f;
    return ESP_OK;
}

esp_err_t dsp_engine_get_character_diagnostics(dsp_character_diagnostics_t *out)
{
    if (!out)
        return ESP_ERR_INVALID_ARG;

    memset(out, 0, sizeof(*out));
    out->stage_mask = (uint8_t)DSP_CHARACTER_STAGE_MASK_ALL;
    out->feature_mask = (uint8_t)DSP_CHARACTER_FEATURE_MASK_ALL;
    out->blocks = atomic_exchange_explicit(
        &s_character_diag_blocks, 0, memory_order_acq_rel);
    out->cpu_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
    out->timing_enabled = dsp_engine_get_character_timing_enabled();

    for (unsigned stage = 0; stage < DSP_CHARACTER_DIAG_SLOTS; ++stage) {
        const uint32_t total_us = atomic_exchange_explicit(
            &s_character_diag_stage_total_us[stage], 0, memory_order_acq_rel);
        out->stage_avg_us[stage] = out->blocks ? total_us / out->blocks : 0;
        out->stage_max_us[stage] = atomic_exchange_explicit(
            &s_character_diag_stage_max_us[stage], 0, memory_order_acq_rel);
    }

    return ESP_OK;
}


/* ============================================================
 * Audio processing
 * ============================================================ */

static const uint8_t * IRAM_ATTR dsp_engine_process_internal(
    const uint8_t *pcm_in,
    uint8_t *pcm_out,
    float *float_out,
    size_t len_bytes,
    size_t *out_len)
{
    if (!out_len)
        return pcm_in;


    *out_len =
        len_bytes;


    if (!pcm_in ||
        len_bytes < 4 ||
        (len_bytes & 0x03) != 0) {

        return pcm_in;
    }

    if (atomic_exchange_explicit(
            &s_stream_reset_requested, false, memory_order_acq_rel)) {
        reset_stream_processing_state();
    }

    /* Local DSP configuration copied from the cached snapshot. */
    bool enabled;
    bool character_enabled;
    uint8_t num_stages;
    float master_linear;
    biquad_coef_t coefs[DSP_NUM_STAGES];
    dsp_character_t character;
    character_filter_coef_t character_filters;

    /*
     * Non-blocking configuration snapshot.
     *
     * The audio task is the only caller of dsp_engine_process(). If a web/API
     * task briefly owns s_lock, reuse the last complete snapshot instead of
     * stalling the real-time consumer and backing up the RAOP ring.
     */
    static struct {
        bool valid;
        bool enabled;
        bool character_enabled;
        uint8_t num_stages;
        float master_linear;
        float low_peak_eq_gain_db;
        float high_peak_eq_gain_db;
        biquad_coef_t coefs[DSP_NUM_STAGES];
        dsp_character_t character;
        character_filter_coef_t character_filters;
    } cached;

    if (!s_lock)
        return pcm_in;

    if (xSemaphoreTake(s_lock, 0) == pdTRUE) {
        cached.enabled = s_enabled;
        cached.num_stages = s_active_num_stages;
        cached.master_linear = s_active_master_linear;
        cached.low_peak_eq_gain_db = s_active_low_peak_eq_gain_db;
        cached.high_peak_eq_gain_db = s_active_high_peak_eq_gain_db;
        memcpy(cached.coefs, s_active_coefs, sizeof(cached.coefs));

        cached.character = s_character;
        cached.character_enabled = cached.character.enabled;
        cached.character_filters = s_character_filters;
        cached.valid = true;

        xSemaphoreGive(s_lock);
    } else if (!cached.valid) {
        /* Startup contention: pass this first frame through rather than wait. */
        return pcm_in;
    }

    enabled = cached.enabled;
    num_stages = cached.num_stages;
    master_linear = cached.master_linear;
    memcpy(coefs, cached.coefs, sizeof(coefs));
    character = cached.character;
    character_enabled = cached.character_enabled;
    character_filters = cached.character_filters;

    /* HF controls are atomically snapshotted once per PCM block. */
    const bool character_hf_a_requested = atomic_load_explicit(
        &s_character_hf_a_enabled, memory_order_acquire);
    const bool character_hf_b_requested = atomic_load_explicit(
        &s_character_hf_b_enabled, memory_order_acquire);
    const float character_hf_a_strength = (float)atomic_load_explicit(
        &s_character_hf_a_strength_pct, memory_order_acquire) * 0.01f;
    const float character_hf_b_strength = (float)atomic_load_explicit(
        &s_character_hf_b_strength_pct, memory_order_acquire) * 0.01f;
    const bool dynamic_loudness_requested = atomic_load_explicit(
        &s_dynamic_loudness_enabled, memory_order_acquire);
    const bool character_volume_aware_requested = character_enabled &&
        (character.dynamic_saturation_enabled || character.air_pct > 0.001f);
    const bool output_volume_requested = dynamic_loudness_requested ||
        character_volume_aware_requested;
    /* Shared AirPlay-volume envelope: full quiet-volume influence by 30%,
     * smoothly reduced to its Room floor by 50%, then held constant. */
    const float target_output_volume = output_volume_requested
        ? (float)atomic_load_explicit(
            &s_output_volume_q, memory_order_acquire) * 0.000001f
        : 1.0f;
    const float low_volume_blend = clampf_local(
        (0.50f - target_output_volume) * 5.0f, 0.0f, 1.0f);
    const float dynamic_volume_scale = 0.80f + 0.20f * low_volume_blend;
    const float presence_volume_scale = 0.65f + 0.35f * low_volume_blend;

    /*
     * Adaptive Sub Bass follows the normalized AirPlay slider directly.
     * Full boost through 30%, linear taper from 30% to 50%, then unity.
     * This is intentionally independent of SPL calibration and preset master.
     */
    float target_loudness_bass = 1.0f;
    if (dynamic_loudness_requested && target_output_volume <= 0.50f) {
        const float bass_max_db = (float)atomic_load_explicit(
            &s_dynamic_bass_max_db, memory_order_acquire);
        const float compensation_ratio = clampf_local(
            (0.50f - target_output_volume) * 5.0f, 0.0f, 1.0f);
        const float bass_compensation_db = bass_max_db * compensation_ratio;
        target_loudness_bass = db_to_linear(bass_compensation_db);
    }


    /*
     * Global bypass.
     */

    if (!enabled) {
        if (s_character_state.running)
            reset_character_states();
        else if (s_character_hf_state.history_active)
            memset(&s_character_hf_state, 0, sizeof(s_character_hf_state));

        /*
         * Keep subsonic protection, output master trim and optional
         * low-volume compensation active in global bypass. AirPlay volume
         * is applied after Stereo Spatial by the final I2S output stage.
         */
        const int16_t *bypass_in = (const int16_t *)pcm_in;
        int16_t *bypass_out = float_out
            ? NULL
            : (int16_t *)(pcm_out ? pcm_out : s_scratch);
        if (!float_out && !pcm_out) {
            if (!s_scratch || len_bytes > s_scratch_len)
                return pcm_in;
            memcpy(bypass_out, pcm_in, len_bytes);
            bypass_in = bypass_out;
        }

        const size_t bypass_frames = len_bytes / 4U;
        const bool loudness_active =
            fabsf(target_loudness_bass - 1.0f) > 0.0001f ||
            fabsf(s_output_state.bass_gain - 1.0f) > 0.0001f;

        for (size_t frame = 0; frame < bypass_frames; ++frame) {
            if (loudness_active) {
                s_output_state.bass_gain += character_filters.loudness_gain_alpha *
                    (target_loudness_bass - s_output_state.bass_gain);
            }

            float left = (float)bypass_in[frame * 2U] * (1.0f / 32768.0f);
            float right = (float)bypass_in[frame * 2U + 1U] * (1.0f / 32768.0f);

            left = subsonic_hpf_process_sample(left, 0U);
            right = subsonic_hpf_process_sample(right, 1U);

            if (loudness_active) {
                if (!s_output_state.filter_initialized[0]) {
                    s_output_state.low_lp[0] = left;
                    s_output_state.filter_initialized[0] = true;
                }
                if (!s_output_state.filter_initialized[1]) {
                    s_output_state.low_lp[1] = right;
                    s_output_state.filter_initialized[1] = true;
                }

                s_output_state.low_lp[0] += character_filters.loudness_low_alpha *
                    (left - s_output_state.low_lp[0]);
                s_output_state.low_lp[1] += character_filters.loudness_low_alpha *
                    (right - s_output_state.low_lp[1]);
                left += s_output_state.low_lp[0] * (s_output_state.bass_gain - 1.0f);
                right += s_output_state.low_lp[1] * (s_output_state.bass_gain - 1.0f);
            }

            /* Bypass omits PEQ/Character but retains smoothed preset master. */
            s_output_state.master_gain = smooth_master_gain(
                s_output_state.master_gain, master_linear);
            left *= s_output_state.master_gain;
            right *= s_output_state.master_gain;

            if (float_out) {
                /* Float path is limited once, after Spatial and AirPlay gain. */
                float_out[frame * 2U] = left;
                float_out[frame * 2U + 1U] = right;
            } else {
                /* Preserve the legacy PCM16 limiter and output range. */
                const float knee = 0.94f;
                const float range = 0.045f;
                const float peak = fmaxf(fabsf(left), fabsf(right));
                if (peak > knee) {
                    const float over = peak - knee;
                    const float limited_peak =
                        knee + over / (1.0f + over / range);
                    const float linked_gain = limited_peak / peak;
                    left *= linked_gain;
                    right *= linked_gain;
                }
                left = clampf_local(left, -0.985f, 0.985f);
                right = clampf_local(right, -0.985f, 0.985f);
                bypass_out[frame * 2U] = float_to_pcm16_rounded(left);
                bypass_out[frame * 2U + 1U] = float_to_pcm16_rounded(right);
            }
        }

        if (fabsf(target_loudness_bass - 1.0f) < 0.0001f &&
            fabsf(s_output_state.bass_gain - 1.0f) < 0.0002f) {
            s_output_state.bass_gain = 1.0f;
            s_output_state.filter_initialized[0] = false;
            s_output_state.filter_initialized[1] = false;
        }

        *out_len = float_out ? bypass_frames * 2U * sizeof(float) : len_bytes;
        return float_out
            ? (const uint8_t *)float_out
            : (pcm_out ? pcm_out : s_scratch);
    }


    /* Stages and core Character parameters are permanently enabled.
     * Compile-time constants avoid per-frame atomic mask reads and branches. */
    const uint32_t diag_stage_mask = DSP_CHARACTER_STAGE_MASK_ALL;
    const bool diag_warmth = true;
    const bool diag_detail = true;
    const bool diag_drive = true;

    const size_t frames =
        len_bytes / 4;


    const size_t required =
        len_bytes;


    /*
     * Scratch buffer.
     */

    if (!float_out && !pcm_out && (!s_scratch || required > s_scratch_len)) {
        ESP_LOGE(
            TAG,
            "PCM frame exceeds preallocated DSP scratch: %u > %u",
            (unsigned)required,
            (unsigned)s_scratch_len
        );
        return pcm_in;
    }


#if !CONFIG_DSP_PEQ_USE_ESP_DSP && !CONFIG_DSP_PEQ_USE_ESP_DSP_AES3
    const int16_t *in =
        (const int16_t *)pcm_in;

    /* Initialise or retarget the native PEQ ramp once per input block. */
    if (!s_peq_runtime_initialized) {
        static const biquad_coef_t identity = {
            .b0 = 1.0f, .b1 = 0.0f, .b2 = 0.0f, .a1 = 0.0f, .a2 = 0.0f
        };
        for (uint8_t stage = 0; stage < DSP_NUM_STAGES; ++stage) {
            const biquad_coef_t target =
                (stage < num_stages) ? coefs[stage] : identity;
            s_peq_runtime_coefs[stage] = target;
            s_peq_target_coefs[stage] = target;
            memset(&s_peq_coef_steps[stage], 0, sizeof(biquad_coef_t));
        }
        s_peq_target_num_stages = num_stages;
        s_peq_transition_remaining = 0;
        s_peq_runtime_initialized = true;
    } else {
        static const biquad_coef_t identity = {
            .b0 = 1.0f, .b1 = 0.0f, .b2 = 0.0f, .a1 = 0.0f, .a2 = 0.0f
        };
        bool changed = (num_stages != s_peq_target_num_stages);
        for (uint8_t stage = 0; stage < DSP_NUM_STAGES && !changed; ++stage) {
            const biquad_coef_t *target =
                (stage < num_stages) ? &coefs[stage] : &identity;
            changed = memcmp(&s_peq_target_coefs[stage], target,
                             sizeof(biquad_coef_t)) != 0;
        }

        if (changed) {
            s_peq_target_num_stages = num_stages;
            s_peq_transition_remaining = DSP_PEQ_TRANSITION_SAMPLES;
            for (uint8_t stage = 0; stage < DSP_NUM_STAGES; ++stage) {
                const biquad_coef_t target =
                    (stage < num_stages) ? coefs[stage] : identity;
                s_peq_target_coefs[stage] = target;
                biquad_coef_t *step = &s_peq_coef_steps[stage];
                const biquad_coef_t *current = &s_peq_runtime_coefs[stage];
                step->b0 = (target.b0 - current->b0) / (float)DSP_PEQ_TRANSITION_SAMPLES;
                step->b1 = (target.b1 - current->b1) / (float)DSP_PEQ_TRANSITION_SAMPLES;
                step->b2 = (target.b2 - current->b2) / (float)DSP_PEQ_TRANSITION_SAMPLES;
                step->a1 = (target.a1 - current->a1) / (float)DSP_PEQ_TRANSITION_SAMPLES;
                step->a2 = (target.a2 - current->a2) / (float)DSP_PEQ_TRANSITION_SAMPLES;
            }
        }
    }
#endif

    /*
     * Phase 2: the pipeline tap may supply its DSP-ring frame as the
     * destination. In-place operation removes the scratch-to-frame copy.
     * The legacy API still uses s_scratch and keeps its original semantics.
     */
    int16_t *out = float_out
        ? NULL
        : (int16_t *)(pcm_out ? pcm_out : s_scratch);

#if CONFIG_DSP_PEQ_USE_ESP_DSP_AES3
    if (frames > DSP_PEQ_MAX_FRAMES) {
        return pcm_in;
    }

    /* PCM16 -> planar float channels. */
    const int16_t *pcm_samples = (const int16_t *)pcm_in;
    const float pcm_scale = 1.0f / 32768.0f;
    for (size_t frame = 0; frame < frames; ++frame) {
        s_peq_left[frame] = (float)pcm_samples[frame * 2U] * pcm_scale;
        s_peq_right[frame] = (float)pcm_samples[frame * 2U + 1U] * pcm_scale;
    }

    /*
     * Run each channel through the mono DF-II block kernel. On current
     * ESP-DSP releases, dsps_biquad_f32 can dispatch to the ESP32-S3 AES3
     * assembly when CONFIG_DSP_OPTIMIZED selects optimized kernels.
     */
    for (uint8_t stage = 0; stage < num_stages; ++stage) {
        float *coeff = (float *)&coefs[stage];
        if (dsps_biquad_f32(s_peq_left, s_peq_left, (int)frames,
                            coeff, s_peq_state[stage][0]) != ESP_OK ||
            dsps_biquad_f32(s_peq_right, s_peq_right, (int)frames,
                            coeff, s_peq_state[stage][1]) != ESP_OK) {
            return pcm_in;
        }
    }
#elif CONFIG_DSP_PEQ_USE_ESP_DSP
    if ((frames * 2U) > DSP_PEQ_MAX_FLOATS) {
        return pcm_in;
    }

    /* PCM16 -> interleaved float once per block. */
    const int16_t *pcm_samples = (const int16_t *)pcm_in;
    const float pcm_scale = 1.0f / 32768.0f;
    for (size_t sample = 0; sample < frames * 2U; ++sample) {
        s_peq_interleaved[sample] = (float)pcm_samples[sample] * pcm_scale;
    }

    /*
     * Run the complete PEQ cascade block-wise. ESP-DSP's stereo kernel
     * consumes L/R interleaved samples and keeps two DF-II states/channel.
     * Filter coefficients are unchanged; only the state realization differs
     * from the native transposed DF-II implementation.
     */
    for (uint8_t stage = 0; stage < num_stages; ++stage) {
        if (dsps_biquad_sf32(
                s_peq_interleaved,
                s_peq_interleaved,
                (int)frames,
                (float *)&coefs[stage],
                s_peq_state[stage]) != ESP_OK) {
            return pcm_in;
        }
    }
#endif


    /*
     * V6 Phase 1: preserve the 12 ms exponential control time constant at
     * the block boundary, then linearly ramp the derived coefficients across
     * this PCM block. The detector, ADAA and nonlinear transfer are unchanged.
     */
    const float character_control_smooth = 0.00188786049f;
    static size_t cached_control_frames = 0;
    static float cached_block_alpha = 0.0f;
    static float cached_inv_frames = 0.0f;
    if (frames != cached_control_frames) {
        const float block_decay = powf(
            1.0f - character_control_smooth, (float)frames);
        cached_block_alpha = 1.0f - block_decay;
        cached_inv_frames = 1.0f / (float)frames;
        cached_control_frames = frames;
    }
    const float block_alpha = cached_block_alpha;
    const float inv_frames = cached_inv_frames;

    const bool loudness_active =
        fabsf(target_loudness_bass - 1.0f) > 0.0001f ||
        fabsf(s_output_state.bass_gain - 1.0f) > 0.0001f;

    character_state_t *cs = &s_character_state;

    /* V8 controls are sampled once per PCM block; no atomics in the sample loop. */
    const bool v8_p1_enabled = atomic_load_explicit(
        &s_character_v8_p1_enabled, memory_order_acquire);
    const bool v8_p2_enabled = atomic_load_explicit(
        &s_character_v8_p2_enabled, memory_order_acquire);
    const bool v8_p3_enabled = atomic_load_explicit(
        &s_character_v8_p3_enabled, memory_order_acquire);
    const bool v8_p3_meter_enabled = atomic_load_explicit(
        &s_character_v8_p3_meter_enabled, memory_order_acquire);
    const uint32_t meter_generation = atomic_load_explicit(
        &s_character_v8_meter_generation, memory_order_acquire);
    if (meter_generation != s_character_v8_meter_generation_seen) {
        memset(s_character_v8_stage_source_state, 0,
               sizeof(s_character_v8_stage_source_state));
        memset(s_character_v8_stage_order_residual_hpf, 0,
               sizeof(s_character_v8_stage_order_residual_hpf));
        memset(s_character_v8_hf_pre_character_band_a, 0,
               sizeof(s_character_v8_hf_pre_character_band_a));
        memset(s_character_v8_hf_character_component_band_a, 0,
               sizeof(s_character_v8_hf_character_component_band_a));
        s_character_v8_meter_generation_seen = meter_generation;
    }
    const uint32_t h2_density_target_q = atomic_load_explicit(
        &s_character_h2_density_x100, memory_order_acquire);
    const uint32_t h3_density_target_q = atomic_load_explicit(
        &s_character_h3_density_x100, memory_order_acquire);
    const uint32_t v8_p1_strength_q = atomic_load_explicit(
        &s_character_v8_p1_strength_pct, memory_order_relaxed);
    const uint32_t v8_p2_strength_q = atomic_load_explicit(
        &s_character_v8_p2_strength_pct, memory_order_relaxed);
    const uint32_t v8_p3_budget_q = atomic_load_explicit(
        &s_character_v8_p3_budget_pct, memory_order_relaxed);
    const uint32_t v8_p3_max_reduction_q = atomic_load_explicit(
        &s_character_v8_p3_max_reduction_pct, memory_order_relaxed);
    const bool v8_p3_measure_active = v8_p3_meter_enabled || v8_p3_enabled;
    /* Do not carry an old programme's RMS reference into a later P3 session. */
    if (!v8_p3_measure_active) {
        cs->v8_p3_dry_env = 0.0f;
        cs->v8_p3_harmonic_env = 0.0f;
    }
    if (!v8_p3_meter_enabled) {
        cs->v8_p3_stage1_harmonic_env = 0.0f;
        cs->v8_p3_stage1_dry_env = 0.0f;
        cs->v8_p3_stage1_h2_env = 0.0f;
        cs->v8_p3_stage1_h3_env = 0.0f;
        cs->v8_p3_stage2_harmonic_env = 0.0f;
        cs->v8_p3_stage2_dry_env = 0.0f;
        cs->v8_p3_stage2_h2_env = 0.0f;
        cs->v8_p3_stage2_h3_env = 0.0f;
        cs->v8_p3_hf_air_harmonic_env = 0.0f;
        cs->v8_p3_hf_air_source_env = 0.0f;
        cs->v8_p3_hf_pre_character_source_env = 0.0f;
        cs->v8_p3_hf_character_component_env = 0.0f;
        cs->v8_p3_inband_dry_env = 0.0f;
        cs->v8_p3_inband_harmonic_env = 0.0f;
        memset(s_character_v8_stage_residual_hpf, 0,
               sizeof(s_character_v8_stage_residual_hpf));
        memset(s_character_v8_inband_state, 0,
               sizeof(s_character_v8_inband_state));
        memset(s_character_v8_inband_harmonic_lpf, 0,
               sizeof(s_character_v8_inband_harmonic_lpf));
    }
    float v8_p3_dry_energy = 0.0f;
    float v8_p3_harmonic_energy = 0.0f;
    float v8_p3_stage_harmonic_energy[CHARACTER_STAGE_COUNT] = {0.0f, 0.0f};
    float v8_p3_stage_h2_energy[CHARACTER_STAGE_COUNT] = {0.0f, 0.0f};
    float v8_p3_stage_h3_energy[CHARACTER_STAGE_COUNT] = {0.0f, 0.0f};
    float v8_p3_stage_dry_energy[CHARACTER_STAGE_COUNT] = {0.0f, 0.0f};
    float v8_p3_hf_air_energy = 0.0f;
    float v8_p3_hf_air_source_energy = 0.0f;
    float v8_p3_hf_pre_character_source_energy = 0.0f;
    float v8_p3_hf_character_component_energy = 0.0f;
    float v8_p3_inband_dry_energy = 0.0f;
    float v8_p3_inband_harmonic_energy = 0.0f;

    /* Block-local activity statistics; published once after the sample loop. */
    float v8_p1_activity_sum = 0.0f;
    float v8_p2_activity_sum = 0.0f;
    float v8_p12_h2_cut_sum = 0.0f;
    float v8_p12_h3_cut_sum = 0.0f;
    uint32_t v8_p1_activity_count = 0U;
    uint32_t v8_p2_activity_count = 0U;
    uint32_t v8_p12_cut_count = 0U;

    /* P1/P2 settings ramp with the existing block control smoothing. */
    const float v8_p1_start = cs->v8_p1_amount;
    const float v8_p2_start = cs->v8_p2_amount;
    const float v8_p1_target = v8_p1_enabled
        ? (float)v8_p1_strength_q * 0.01f : 0.0f;
    const float v8_p2_target = v8_p2_enabled
        ? (float)v8_p2_strength_q * 0.01f : 0.0f;
    const float v8_p1_end = v8_p1_start +
        block_alpha * (v8_p1_target - v8_p1_start);
    const float v8_p2_end = v8_p2_start +
        block_alpha * (v8_p2_target - v8_p2_start);
    cs->v8_p1_amount = v8_p1_end;
    cs->v8_p2_amount = v8_p2_end;
    float current_v8_p1_amount = v8_p1_start;
    float current_v8_p2_amount = v8_p2_start;
    const float v8_p1_amount_step = (v8_p1_end - v8_p1_start) * inv_frames;
    const float v8_p2_amount_step = (v8_p2_end - v8_p2_start) * inv_frames;
    const bool v8_p1_active =
        v8_p1_start > 0.0001f || v8_p1_end > 0.0001f;
    const bool v8_p2_active =
        v8_p2_start > 0.0001f || v8_p2_end > 0.0001f;
    if (!v8_p1_active) {
        for (unsigned stage = 0; stage < CHARACTER_STAGE_COUNT; ++stage) {
            cs->stage[stage].p1_level_valid[0] = false;
            cs->stage[stage].p1_level_valid[1] = false;
        }
    }

    /* P3 uses the previous block's linked RMS envelope, then ramps gain over this block. */
    const float p3_gain_start = cs->v8_p3_gain;
    float p3_target_gain = 1.0f;
    if (v8_p3_enabled && cs->v8_p3_dry_env > 0.0001f &&
        cs->v8_p3_harmonic_env > 0.0f) {
        const float harmonic_ratio =
            cs->v8_p3_harmonic_env / cs->v8_p3_dry_env;
        const float budget_ratio = (float)v8_p3_budget_q * 0.01f;
        if (harmonic_ratio > budget_ratio) {
            p3_target_gain = budget_ratio / harmonic_ratio;
            const float minimum_gain =
                1.0f - (float)v8_p3_max_reduction_q * 0.01f;
            if (p3_target_gain < minimum_gain)
                p3_target_gain = minimum_gain;
            if (p3_target_gain > 1.0f)
                p3_target_gain = 1.0f;
        }
    }
    const float p3_gain_alpha = (p3_target_gain < p3_gain_start)
        ? 0.30f : 0.06f;
    const float p3_gain_end = p3_gain_start +
        p3_gain_alpha * (p3_target_gain - p3_gain_start);
    cs->v8_p3_gain = p3_gain_end;
    float current_v8_p3_gain = p3_gain_start;
    const float v8_p3_gain_step = (p3_gain_end - p3_gain_start) * inv_frames;
    const bool v8_p3_gain_active =
        v8_p3_enabled || p3_gain_start < 0.99999f || p3_gain_end < 0.99999f;

    const float target_warmth =
        (character_enabled && diag_warmth)
        ? character.warmth_pct * 0.01f : 0.0f;
    const float target_detail =
        (character_enabled && diag_detail)
        ? character.detail_pct * 0.01f : 0.0f;
    const float target_drive =
        (character_enabled && diag_drive)
        ? character.drive_pct * 0.01f : 0.0f;
    const float target_interaction =
        (character_enabled && character.harmonic_interaction_enabled)
        ? character.harmonic_interaction_pct * 0.01f : 0.0f;
    /* Character texture follows both programme-band energy and the AirPlay
     * listening level; Room retains a reduced non-zero floor above 50%. */
    const float target_dynamic =
        (character_enabled && character.dynamic_saturation_enabled)
        ? character.dynamic_saturation_pct * 0.01f * dynamic_volume_scale : 0.0f;
    const float target_air_harmonic =
        (character_enabled && diag_detail)
        ? character.air_pct * 0.01f * presence_volume_scale : 0.0f;

    const float warmth_start = cs->warmth;
    const float detail_start = cs->detail;
    const float drive_start = cs->drive;
    const float interaction_start = cs->interaction;
    const float dynamic_start = cs->dynamic_saturation;
    const float air_start = cs->air_harmonic;

    const float warmth_end =
        warmth_start + block_alpha * (target_warmth - warmth_start);
    const float detail_end =
        detail_start + block_alpha * (target_detail - detail_start);
    const float drive_end =
        drive_start + block_alpha * (target_drive - drive_start);
    const float interaction_end =
        interaction_start + block_alpha * (target_interaction - interaction_start);
    const float dynamic_end =
        dynamic_start + block_alpha * (target_dynamic - dynamic_start);
    const float air_end =
        air_start + block_alpha * (target_air_harmonic - air_start);

    cs->warmth = warmth_end;
    cs->detail = detail_end;
    cs->drive = drive_end;
    cs->interaction = interaction_end;
    cs->dynamic_saturation = dynamic_end;
    cs->air_harmonic = air_end;

    float current_air_harmonic = air_start;
    const float air_harmonic_step = (air_end - air_start) * inv_frames;

    character_gain_coeffs_t gain_start;
    character_gain_coeffs_t gain_end;
    character_calculate_gain_coeffs(
        warmth_start, detail_start, drive_start,
        interaction_start, dynamic_start, diag_drive, &gain_start);
    character_calculate_gain_coeffs(
        warmth_end, detail_end, drive_end,
        interaction_end, dynamic_end, diag_drive, &gain_end);

    /* Discrete 1x-4x audit settings ramp at block rate to avoid gain steps. */
    const float h2_density_start = cs->h2_density_scale;
    const float h3_density_start = cs->h3_density_scale;
    const float h2_density_target = (float)h2_density_target_q * 0.01f;
    const float h3_density_target = (float)h3_density_target_q * 0.01f;
    const float h2_density_end = h2_density_start +
        block_alpha * (h2_density_target - h2_density_start);
    const float h3_density_end = h3_density_start +
        block_alpha * (h3_density_target - h3_density_start);
    cs->h2_density_scale = h2_density_end;
    cs->h3_density_scale = h3_density_end;

    for (unsigned stage = 0; stage < CHARACTER_STAGE_COUNT; ++stage) {
        gain_start.h2_gain[stage] *= h2_density_start;
        gain_end.h2_gain[stage] *= h2_density_end;
        gain_start.h3_gain[stage] *= h3_density_start;
        gain_end.h3_gain[stage] *= h3_density_end;
    }

    float current_h2_gain[CHARACTER_STAGE_COUNT] = {
        gain_start.h2_gain[0], gain_start.h2_gain[1]
    };
    float current_h3_gain[CHARACTER_STAGE_COUNT] = {
        gain_start.h3_gain[0], gain_start.h3_gain[1]
    };
    const float h2_gain_step[CHARACTER_STAGE_COUNT] = {
        (gain_end.h2_gain[0] - gain_start.h2_gain[0]) * inv_frames,
        (gain_end.h2_gain[1] - gain_start.h2_gain[1]) * inv_frames
    };
    const float h3_gain_step[CHARACTER_STAGE_COUNT] = {
        (gain_end.h3_gain[0] - gain_start.h3_gain[0]) * inv_frames,
        (gain_end.h3_gain[1] - gain_start.h3_gain[1]) * inv_frames
    };

    float current_im_guard = gain_start.im_guard_amount;
    const float im_guard_step =
        (gain_end.im_guard_amount - gain_start.im_guard_amount) * inv_frames;
    float current_dynamic_scale = gain_start.dynamic_scale;
    const float dynamic_scale_step =
        (gain_end.dynamic_scale - gain_start.dynamic_scale) * inv_frames;
    float current_interaction_scale = gain_start.interaction_scale;
    const float interaction_scale_step =
        (gain_end.interaction_scale - gain_start.interaction_scale) * inv_frames;

    const float max_dynamic_scale = fmaxf(
        gain_start.dynamic_scale, gain_end.dynamic_scale);
    const float max_interaction_scale = fmaxf(
        gain_start.interaction_scale, gain_end.interaction_scale);
    const bool dynamic_active = max_dynamic_scale > 0.0000002f;

    uint8_t active_stage_mask = 0;
    for (unsigned stage = 0; stage < CHARACTER_STAGE_COUNT; ++stage) {
        const float max_gain = fmaxf(
            gain_start.h2_gain[stage] + gain_start.h3_gain[stage],
            gain_end.h2_gain[stage] + gain_end.h3_gain[stage]);
        if ((diag_stage_mask & (1U << stage)) &&
            max_gain > 0.0000001f) {
            active_stage_mask |= (uint8_t)(1U << stage);
        }
    }

    const bool interaction_for_stage2 =
        (active_stage_mask & DSP_CHARACTER_STAGE_1) != 0 &&
        max_interaction_scale > 0.00000025f;
    const uint8_t stages_just_disabled =
        s_character_active_stage_mask & (uint8_t)(~active_stage_mask);

    /* Prevent stale bypassed-stage residuals entering the shared HPF. */
    if (active_stage_mask != s_character_active_stage_mask) {
        memset(s_character_residual_hpf, 0,
               sizeof(s_character_residual_hpf));
        /* Meter-only stage filters must restart with the same source topology. */
        memset(s_character_v8_stage_residual_hpf, 0,
               sizeof(s_character_v8_stage_residual_hpf));
        memset(s_character_v8_stage_order_residual_hpf, 0,
               sizeof(s_character_v8_stage_order_residual_hpf));
        memset(s_character_v8_inband_harmonic_lpf, 0,
               sizeof(s_character_v8_inband_harmonic_lpf));
    }

    for (unsigned stage = 0; stage < CHARACTER_STAGE_COUNT; ++stage) {
        if (stages_just_disabled & (1U << stage)) {
            memset(&cs->stage[stage], 0, sizeof(cs->stage[stage]));
        }
    }
    s_character_active_stage_mask = active_stage_mask;

#if CONFIG_DSP_CHARACTER_PROFILE
    /* Runtime opt-in: OFF skips every cycle-counter read and timing counter update. */
    const bool character_timing_active = atomic_load_explicit(
        &s_character_timing_enabled, memory_order_relaxed);
    uint32_t character_stage_cycles[DSP_CHARACTER_DIAG_SLOTS];
    if (character_timing_active) {
        memset(character_stage_cycles, 0, sizeof(character_stage_cycles));
    }
#endif

    /* Read HF V2 controls once per block; avoid atomics in the sample loop. */
    const bool hf_v2_soft_decision = atomic_load_explicit(
        &s_character_hf_v2_soft_decision, memory_order_acquire);
    const bool hf_v2_stereo_link = atomic_load_explicit(
        &s_character_hf_v2_stereo_link, memory_order_acquire);
    const bool hf_v2_spectral_flux = atomic_load_explicit(
        &s_character_hf_v2_spectral_flux, memory_order_acquire);
    float hf_block_power_a = 0.0f;
    float hf_block_power_b = 0.0f;

    for (size_t i = 0;
         i < frames;
         i++) {
        /* Keep Character-generated residual separate from dry and HF transient paths. */
        float v8_p3_harmonic_l = 0.0f;
        float v8_p3_harmonic_r = 0.0f;
        float v8_p3_core_harmonic_l = 0.0f;
        float v8_p3_core_harmonic_r = 0.0f;
        float v8_p3_hf_air_l = 0.0f;
        float v8_p3_hf_air_r = 0.0f;
        if (v8_p1_active)
            current_v8_p1_amount += v8_p1_amount_step;
        if (v8_p2_active)
            current_v8_p2_amount += v8_p2_amount_step;
        if (v8_p3_gain_active)
            current_v8_p3_gain += v8_p3_gain_step;

        current_h2_gain[0] += h2_gain_step[0];
        current_h2_gain[1] += h2_gain_step[1];
        current_h3_gain[1] += h3_gain_step[1];
        current_air_harmonic += air_harmonic_step;
        current_im_guard += im_guard_step;
        if (dynamic_active)
            current_dynamic_scale += dynamic_scale_step;
        if (interaction_for_stage2)
            current_interaction_scale += interaction_scale_step;

        if (loudness_active) {
            s_output_state.bass_gain += character_filters.loudness_gain_alpha *
                (target_loudness_bass - s_output_state.bass_gain);
        }

#if CONFIG_DSP_PEQ_USE_ESP_DSP_AES3
        float yl = s_peq_left[i];
        float yr = s_peq_right[i];
#elif CONFIG_DSP_PEQ_USE_ESP_DSP
        float yl = s_peq_interleaved[i * 2U];
        float yr = s_peq_interleaved[i * 2U + 1U];
#else
        float yl = (float)in[i * 2U] * (1.0f / 32768.0f);
        float yr = (float)in[i * 2U + 1U] * (1.0f / 32768.0f);

        if (s_peq_transition_remaining > 0U) {
            for (uint8_t stage = 0; stage < DSP_NUM_STAGES; ++stage) {
                s_peq_runtime_coefs[stage].b0 += s_peq_coef_steps[stage].b0;
                s_peq_runtime_coefs[stage].b1 += s_peq_coef_steps[stage].b1;
                s_peq_runtime_coefs[stage].b2 += s_peq_coef_steps[stage].b2;
                s_peq_runtime_coefs[stage].a1 += s_peq_coef_steps[stage].a1;
                s_peq_runtime_coefs[stage].a2 += s_peq_coef_steps[stage].a2;
            }
            s_peq_transition_remaining--;
            if (s_peq_transition_remaining == 0U) {
                memcpy(s_peq_runtime_coefs, s_peq_target_coefs,
                       sizeof(s_peq_runtime_coefs));
            }
        }

        /* Native transposed DF-II PEQ with sample-accurate coefficient ramp. */
        for (uint8_t stage = 0; stage < DSP_NUM_STAGES; ++stage) {
            const biquad_coef_t *c = &s_peq_runtime_coefs[stage];
            yl = biquad_process_sample(yl, c, &s_state[stage][0]);
            yr = biquad_process_sample(yr, c, &s_state[stage][1]);
        }
#endif

        /* P3 reference: post-PEQ programme energy, before harmonic generation. */
        if (v8_p3_measure_active)
            v8_p3_dry_energy += yl * yl + yr * yr;
        if (v8_p3_meter_enabled) {
            /* Meter-only 80-1400 Hz dry reference. */
            float inband_l = biquad_process_sample(
                yl, &character_filters.stage[0].input_hpf,
                &s_character_v8_inband_state[0][0]);
            float inband_r = biquad_process_sample(
                yr, &character_filters.stage[0].input_hpf,
                &s_character_v8_inband_state[1][0]);
            inband_l = biquad_process_sample(
                inband_l, &character_filters.stage[1].input_lpf,
                &s_character_v8_inband_state[0][1]);
            inband_r = biquad_process_sample(
                inband_r, &character_filters.stage[1].input_lpf,
                &s_character_v8_inband_state[1][1]);
            v8_p3_inband_dry_energy += inband_l * inband_l + inband_r * inband_r;

            for (unsigned stage = 0; stage < CHARACTER_STAGE_COUNT; ++stage) {
                for (unsigned ch = 0; ch < 2; ++ch) {
                    float source = (ch == 0U) ? yl : yr;
                    source = biquad_process_sample(
                        source, &character_filters.stage[stage].input_hpf,
                        &s_character_v8_stage_source_state[stage][ch][0]);
                    source = biquad_process_sample(
                        source, &character_filters.stage[stage].input_lpf,
                        &s_character_v8_stage_source_state[stage][ch][1]);
                    v8_p3_stage_dry_energy[stage] += source * source;
                }
            }
        }

        /*
         * ----------------------------------------------------
         * Analog Character V5.1 Lite — two-stage parallel model
         * ----------------------------------------------------
         * Stage 1: 80–450 Hz, H2 body.
         * Stage 2: 250 Hz–1.4 kHz, H2 + controllable H3.
         *
         * Harmonic Interaction coordinates Stage 2 against Stage 1 energy.
         * Dynamic Saturation adds a bounded level-dependent harmonic mix.
         * Both controls are optional; no extra nonlinear/filter stage is added.
         */
        {
            character_state_t *cs = &s_character_state;
            const bool character_mix_active =
                (active_stage_mask != 0) || cs->running;

            if (character_mix_active) {
                const float dry[2] = { yl, yr };
                float residual_sum[2] = { 0.0f, 0.0f };

                /* Very gentle 0.3 dB supply-sag analogue, applied to generated harmonics only. */
                const float linked_input_peak = fmaxf(fabsf(dry[0]), fabsf(dry[1]));
                const float sag_env_alpha =
                    (linked_input_peak > cs->sag_envelope)
                    ? character_filters.sag_attack_alpha
                    : character_filters.sag_release_alpha;
                cs->sag_envelope += sag_env_alpha *
                    (linked_input_peak - cs->sag_envelope);
                const float sag_depth_db = 0.30f * clampf_local(
                    (cs->sag_envelope - 0.40f) * (1.0f / 0.55f), 0.0f, 1.0f);
                /* Second-order exp approximation over a maximum 0.3 dB range;
                 * avoids powf() in the per-sample real-time loop. */
                const float sag_x = 0.11512925f * sag_depth_db;
                const float sag_target_gain =
                    1.0f - sag_x + 0.5f * sag_x * sag_x;
                const float sag_gain_alpha =
                    (sag_target_gain < cs->sag_gain)
                    ? character_filters.sag_attack_alpha
                    : character_filters.sag_release_alpha;
                cs->sag_gain += sag_gain_alpha * (sag_target_gain - cs->sag_gain);

                /* Read both RMS envelopes before either stage is updated.
                 * Direct reads remove the temporary snapshot array and its copy
                 * pass while preserving the same per-sample, order-independent P2
                 * decision. */
                float p2_upper_dominance = 0.0f;
                float p2_lower_dominance = 0.0f;
                if (v8_p2_active) {
                    /* Stereo-linked source-band balance: the same P2 allocation
                     * is applied to L/R, avoiding image movement on asymmetric mixes. */
                    float lower_norm = 0.0f;
                    float upper_norm = 0.0f;
                    for (unsigned ch = 0; ch < 2; ++ch) {
                        const float lower_raw =
                            cs->stage[0].mean_square[ch] * 48.0f;
                        const float upper_raw =
                            cs->stage[1].mean_square[ch] * 32.0f;
                        lower_norm += lower_raw < 1.0f ? lower_raw : 1.0f;
                        upper_norm += upper_raw < 1.0f ? upper_raw : 1.0f;
                    }
                    lower_norm *= 0.5f;
                    upper_norm *= 0.5f;

                    /* Relative dominance keeps P2 effective at quiet listening
                     * levels. The 0.02 floor prevents unstable decisions near silence. */
                    const float dominance_recip =
                        reciprocal_positive_approx(upper_norm + lower_norm + 0.02f);
                    if (upper_norm > lower_norm)
                        p2_upper_dominance =
                            (upper_norm - lower_norm) * dominance_recip;
                    else if (lower_norm > upper_norm)
                        p2_lower_dominance =
                            (lower_norm - upper_norm) * dominance_recip;

                    v8_p2_activity_sum +=
                        p2_upper_dominance + p2_lower_dominance;
                    v8_p2_activity_count++;
                }

                for (unsigned stage = 0; stage < CHARACTER_STAGE_COUNT; ++stage) {
                    if (!(active_stage_mask & (1U << stage)))
                        continue;

#if CONFIG_DSP_CHARACTER_PROFILE
                    const uint32_t stage_start_cycles =
                        character_timing_active ? esp_cpu_get_cycle_count() : 0U;
#endif
                    character_stage_state_t *ss = &cs->stage[stage];
                    const character_stage_filter_t *fc =
                        &character_filters.stage[stage];

                    const bool interaction_for_stage =
                        (stage == 1) && interaction_for_stage2;

                    for (unsigned ch = 0; ch < 2; ++ch) {
                        float band = biquad_process_sample(
                            dry[ch], &fc->input_hpf, &ss->input_hpf[ch]);
                        band = biquad_process_sample(
                            band, &fc->input_lpf, &ss->input_lpf[ch]);
                        const float band_power = band * band;
                        ss->mean_square[ch] += fc->ms_alpha *
                            (band_power - ss->mean_square[ch]);

                        float transient_control = 0.0f;
                        if (v8_p1_active) {
                            const float band_level = fabsf(band);
                            if (!ss->p1_level_valid[ch]) {
                                ss->fast_level[ch] = band_level;
                                ss->slow_level[ch] = band_level;
                                ss->p1_level_valid[ch] = true;
                            } else {
                                const float fast_alpha =
                                    (band_level > ss->fast_level[ch])
                                    ? fc->fast_level_attack_alpha
                                    : fc->fast_level_release_alpha;
                                const float slow_alpha =
                                    (band_level > ss->slow_level[ch])
                                    ? fc->slow_level_attack_alpha
                                    : fc->slow_level_release_alpha;
                                ss->fast_level[ch] += fast_alpha *
                                    (band_level - ss->fast_level[ch]);
                                ss->slow_level[ch] += slow_alpha *
                                    (band_level - ss->slow_level[ch]);
                            }
                            /* Normalize attack excess to the current band level.
                             * The old absolute-difference * 4 curve collapsed toward
                             * zero on ordinary/quiet music, making P1 almost inert. */
                            const float transient_excess =
                                ss->fast_level[ch] -
                                1.25f * ss->slow_level[ch] - 0.0006f;
                            if (transient_excess > 0.0f) {
                                transient_control = clampf_local(
                                    transient_excess *
                                        reciprocal_positive_approx(ss->fast_level[ch] + 0.0012f),
                                    0.0f, 1.0f);
                            }
                            v8_p1_activity_sum += transient_control;
                            v8_p1_activity_count++;
                        }
                        /* The power follower is a convex average of nonnegative
                         * samples, so it cannot become negative in normal operation. */
                        const float mean_square = ss->mean_square[ch];

                        float even_gain = current_h2_gain[stage];
                        float odd_gain = current_h3_gain[stage];

                        /* P1/P2 are experimental reducers. Avoid all cut math in
                         * the sample loop when both controls are bypassed. */
                        if (v8_p1_active || v8_p2_active) {
                            float p1_h2_cut = 0.0f;
                            float p1_h3_cut = 0.0f;
                            if (v8_p1_active && transient_control > 0.0f) {
                                const float transient_amount =
                                    current_v8_p1_amount * transient_control;
                                p1_h2_cut = transient_amount * 0.10f;
                                p1_h3_cut = transient_amount * 0.25f;
                            }

                            float p2_h2_cut = 0.0f;
                            float p2_h3_cut = 0.0f;
                            if (v8_p2_active && current_v8_p2_amount > 0.0001f) {
                                if (stage == 0U) {
                                    p2_h2_cut = (current_v8_p2_amount * 0.16f) *
                                        p2_upper_dominance;
                                } else {
                                    const float lower_weight =
                                        current_v8_p2_amount * p2_lower_dominance;
                                    p2_h2_cut = 0.12f * lower_weight;
                                    p2_h3_cut = 0.30f * lower_weight;
                                }
                            }

                            /* Shared P1+P2 limits: H2 <=20%, H3 <=30% reduction. */
                            const float combined_h2_cut = clampf_local(
                                p1_h2_cut + p2_h2_cut, 0.0f, 0.20f);
                            const float combined_h3_cut = clampf_local(
                                p1_h3_cut + p2_h3_cut, 0.0f, 0.30f);
                            /* Report the effective combined cuts actually applied
                             * after the shared safety ceilings, not requested cuts. */
                            v8_p12_h2_cut_sum += combined_h2_cut;
                            v8_p12_h3_cut_sum += combined_h3_cut;
                            v8_p12_cut_count++;
                            even_gain *= 1.0f - combined_h2_cut;
                            odd_gain *= 1.0f - combined_h3_cut;
                        }

                        const float level_raw = mean_square * 32.0f;
                        const float level_norm = (level_raw < 1.0f)
                            ? level_raw : 1.0f;
                        const float im_guard = 1.0f -
                            current_im_guard * level_norm;

                        /* IM guard remains active in every path; optional
                         * modifiers and their clamp are skipped when OFF. */
                        float harmonic_scale = im_guard;
                        if (dynamic_active) {
                            /* Soft-knee level law: 2x-x^2 gives more useful
                             * lift at ordinary/quiet programme levels without
                             * adding drive at digital silence or above full scale. */
                            const float dynamic_level_norm =
                                level_norm * (2.0f - level_norm);
                            harmonic_scale *=
                                1.0f + current_dynamic_scale * dynamic_level_norm;
                        }
                        if (interaction_for_stage) {
                            const float lower_ms = cs->stage[0].mean_square[ch];
                            const float lower_raw = lower_ms * 48.0f;
                            const float lower_norm = (lower_raw < 1.0f)
                                ? lower_raw : 1.0f;
                            harmonic_scale *=
                                1.0f - current_interaction_scale * lower_norm;
                        }
                        if (dynamic_active || interaction_for_stage) {
                            harmonic_scale = clampf_local(
                                harmonic_scale, 0.65f, 1.25f);
                        }
                        even_gain *= harmonic_scale;
                        odd_gain *= harmonic_scale;

                        float residual;
                        float h2_component = 0.0f;
                        float h3_component = 0.0f;
#if defined(CONFIG_DSP_CHARACTER_USE_ADAA) && CONFIG_DSP_CHARACTER_USE_ADAA
                        if (ss->adaa_valid[ch]) {
                            const float aa_even_gain = 0.5f * (even_gain + ss->prev_even_gain[ch]);
                            const float aa_odd_gain = 0.5f * (odd_gain + ss->prev_odd_gain[ch]);
                            if (stage == 0 || aa_odd_gain == 0.0f) {
                                residual = character_adaa_even_residual(
                                    band, band_power, ss->prev_x[ch], ss->prev_band_power[ch],
                                    mean_square, ss->prev_mean_square[ch], aa_even_gain);
                            } else {
                                residual = character_adaa_poly_residual(
                                    band, band_power, ss->prev_x[ch], ss->prev_band_power[ch],
                                    mean_square, ss->prev_mean_square[ch], aa_even_gain, aa_odd_gain);
                            }
                            if (v8_p3_meter_enabled) {
                                h2_component = character_adaa_even_residual(
                                    band, band_power, ss->prev_x[ch], ss->prev_band_power[ch],
                                    mean_square, ss->prev_mean_square[ch], aa_even_gain);
                                if (stage != 0U && aa_odd_gain != 0.0f) {
                                    h3_component = character_adaa_poly_residual(
                                        band, band_power, ss->prev_x[ch], ss->prev_band_power[ch],
                                        mean_square, ss->prev_mean_square[ch], 0.0f, aa_odd_gain);
                                }
                            }
                        } else {
                            residual = even_gain * (band_power - mean_square) +
                                odd_gain * (band_power * band - 1.5f * mean_square * band);
                            if (v8_p3_meter_enabled) {
                                h2_component = even_gain * (band_power - mean_square);
                                h3_component = odd_gain *
                                    (band_power * band - 1.5f * mean_square * band);
                            }
                            ss->adaa_valid[ch] = true;
                        }
                        ss->prev_x[ch] = band;
                        ss->prev_band_power[ch] = band_power;
                        ss->prev_even_gain[ch] = even_gain;
                        ss->prev_odd_gain[ch] = odd_gain;
                        ss->prev_mean_square[ch] = mean_square;
#else
                        /* Direct polynomial: lower CPU; negligible alias delta in offline tests. */
                        residual = even_gain * (band_power - mean_square) +
                            odd_gain * (band_power * band - 1.5f * mean_square * band);
                        if (v8_p3_meter_enabled) {
                            h2_component = even_gain * (band_power - mean_square);
                            h3_component = odd_gain *
                                (band_power * band - 1.5f * mean_square * band);
                        }
#endif

                        if (v8_p3_meter_enabled) {
                            float stage_residual = biquad_process_sample(
                                residual, &character_filters.residual_hpf[0],
                                &s_character_v8_stage_residual_hpf[stage][ch][0]);
                            stage_residual = biquad_process_sample(
                                stage_residual, &character_filters.residual_hpf[1],
                                &s_character_v8_stage_residual_hpf[stage][ch][1]);
                            stage_residual *= cs->sag_gain;
                            v8_p3_stage_harmonic_energy[stage] +=
                                stage_residual * stage_residual;

                            float h2_filtered = biquad_process_sample(
                                h2_component, &character_filters.residual_hpf[0],
                                &s_character_v8_stage_order_residual_hpf[0][stage][ch][0]);
                            h2_filtered = biquad_process_sample(
                                h2_filtered, &character_filters.residual_hpf[1],
                                &s_character_v8_stage_order_residual_hpf[0][stage][ch][1]);
                            float h3_filtered = biquad_process_sample(
                                h3_component, &character_filters.residual_hpf[0],
                                &s_character_v8_stage_order_residual_hpf[1][stage][ch][0]);
                            h3_filtered = biquad_process_sample(
                                h3_filtered, &character_filters.residual_hpf[1],
                                &s_character_v8_stage_order_residual_hpf[1][stage][ch][1]);
                            h2_filtered *= cs->sag_gain;
                            h3_filtered *= cs->sag_gain;
                            v8_p3_stage_h2_energy[stage] += h2_filtered * h2_filtered;
                            v8_p3_stage_h3_energy[stage] += h3_filtered * h3_filtered;
                        }
                        residual_sum[ch] += residual;
                    }

#if CONFIG_DSP_CHARACTER_PROFILE
                    if (character_timing_active) {
                        character_stage_cycles[stage] +=
                            (uint32_t)(esp_cpu_get_cycle_count() - stage_start_cycles);
                    }
#endif
                }

                /* Both stages share one 80 Hz 4th-order HPF cascade. By linearity,
                 * H(r1) + H(r2) == H(r1 + r2), so filter the sum once. */
#if CONFIG_DSP_CHARACTER_PROFILE
                const uint32_t residual_filter_start =
                    character_timing_active ? esp_cpu_get_cycle_count() : 0U;
#endif
                for (unsigned ch = 0; ch < 2; ++ch) {
                    residual_sum[ch] = biquad_process_sample(
                        residual_sum[ch], &character_filters.residual_hpf[0],
                        &s_character_residual_hpf[ch][0]);
                    residual_sum[ch] = biquad_process_sample(
                        residual_sum[ch], &character_filters.residual_hpf[1],
                        &s_character_residual_hpf[ch][1]);
                }
#if CONFIG_DSP_CHARACTER_PROFILE
                if (character_timing_active) {
                    const uint32_t residual_filter_cycles =
                        (uint32_t)(esp_cpu_get_cycle_count() - residual_filter_start);
                    const bool stage1_profile_active =
                        (active_stage_mask & DSP_CHARACTER_STAGE_1) != 0U;
                    const bool stage2_profile_active =
                        (active_stage_mask & DSP_CHARACTER_STAGE_2) != 0U;
                    if (stage1_profile_active && stage2_profile_active) {
                        /*
                         * The 80 Hz residual HPF processes the sum of both
                         * stages. Split its measured cost evenly so the per-stage
                         * diagnostics do not falsely charge all shared work to
                         * Stage 1 and under-report Stage 2.
                         */
                        character_stage_cycles[0] += residual_filter_cycles / 2U;
                        character_stage_cycles[1] +=
                            residual_filter_cycles - residual_filter_cycles / 2U;
                    } else if (stage1_profile_active) {
                        character_stage_cycles[0] += residual_filter_cycles;
                    } else if (stage2_profile_active) {
                        character_stage_cycles[1] += residual_filter_cycles;
                    }
                }
#endif

                /* Keep generated harmonic contribution separate from dry/transient paths. */
                v8_p3_core_harmonic_l = residual_sum[0] * cs->sag_gain;
                v8_p3_core_harmonic_r = residual_sum[1] * cs->sag_gain;
                v8_p3_harmonic_l = v8_p3_core_harmonic_l;
                v8_p3_harmonic_r = v8_p3_core_harmonic_r;
                yl = dry[0] + v8_p3_harmonic_l;
                yr = dry[1] + v8_p3_harmonic_r;

                cs->running = (active_stage_mask != 0);
                if (!cs->running) {
                    memset(cs->stage, 0, sizeof(cs->stage));
                    memset(s_character_residual_hpf, 0,
                           sizeof(s_character_residual_hpf));
                    /* Clear the sag envelope so a later re-enable starts at unity. */
                    cs->sag_envelope = 0.0f;
                    cs->sag_gain = 1.0f;
                    s_character_active_stage_mask = 0;
                }
            }
        }

        /* Meter-only split of the 2-5 kHz source before HF A/Presence.
         * pre + Character-component reconstructs the post-Character source;
         * this observation path never feeds the audio output. */
        if (v8_p3_meter_enabled) {
            const float pre_l = yl - v8_p3_core_harmonic_l;
            const float pre_r = yr - v8_p3_core_harmonic_r;
            const float pre_band_l = biquad_process_sample(
                pre_l, &character_filters.hf_band_a,
                &s_character_v8_hf_pre_character_band_a[0]);
            const float pre_band_r = biquad_process_sample(
                pre_r, &character_filters.hf_band_a,
                &s_character_v8_hf_pre_character_band_a[1]);
            const float character_band_l = biquad_process_sample(
                v8_p3_core_harmonic_l, &character_filters.hf_band_a,
                &s_character_v8_hf_character_component_band_a[0]);
            const float character_band_r = biquad_process_sample(
                v8_p3_core_harmonic_r, &character_filters.hf_band_a,
                &s_character_v8_hf_character_component_band_a[1]);
            const float post_band_l = pre_band_l + character_band_l;
            const float post_band_r = pre_band_r + character_band_r;
            v8_p3_hf_pre_character_source_energy +=
                pre_band_l * pre_band_l + pre_band_r * pre_band_r;
            v8_p3_hf_character_component_energy +=
                character_band_l * character_band_l +
                character_band_r * character_band_r;
            v8_p3_hf_air_source_energy +=
                post_band_l * post_band_l + post_band_r * post_band_r;
        }

        /*
         * ----------------------------------------------------
         * Analog Character HF V2 — hybrid transient refinement
         * ----------------------------------------------------
         * A: 2–5 kHz articulation and B: 5–10 kHz micro-transients.
         * Both transient paths use a 4x coefficient multiplier; their actual
         * lift depends on detector activity and the HF sibling guard.
         * Soft transient decision, optional stereo-linked detection and a
         * low-cost block spectral-flux proxy are independent A/B controls.
         * HF Harmonic Presence remains a separate source-normalized second-order path.
         */
        {
            character_hf_state_t *hf = &s_character_hf_state;
            const float target_a = character_hf_a_requested
                ? character_hf_a_strength : 0.0f;
            const float target_b = character_hf_b_requested
                ? character_hf_b_strength : 0.0f;
            hf->mix_a += character_filters.hf_mix_alpha * (target_a - hf->mix_a);
            hf->mix_b += character_filters.hf_mix_alpha * (target_b - hf->mix_b);

            const bool a_active =
                target_a > 0.00001f || hf->mix_a > 0.00001f;
            const bool b_active =
                target_b > 0.00001f || hf->mix_b > 0.00001f;
            const bool air_active = current_air_harmonic > 0.00001f;
            const bool hf_active = a_active || b_active || air_active;

#if CONFIG_DSP_CHARACTER_PROFILE
            const uint32_t hf_stage_start_cycles =
                (character_timing_active && hf_active)
                    ? esp_cpu_get_cycle_count() : 0U;
#endif

            if (hf_active) {
                if (!hf->history_active) {
                    memset(hf, 0, sizeof(*hf));
                    /* Start with a neutral flux gate until the first block is measured. */
                    hf->flux_env_a = 1.0f;
                    hf->flux_env_b = 1.0f;
                }
                hf->history_active = true;

                /*
                 * Reset bypassed sub-path state only when its active state changes.
                 * All detector histories are updated in a stable, channel-paired order.
                 */
                if (b_active != hf->b_state_active) {
                    memset(hf->band_b, 0, sizeof(hf->band_b));
                    memset(hf->fast_env_b, 0, sizeof(hf->fast_env_b));
                    memset(hf->slow_env_b, 0, sizeof(hf->slow_env_b));
                    hf->fast_env_b_link = 0.0f;
                    hf->slow_env_b_link = 0.0f;
                    hf->b_state_active = b_active;
                }
                if (air_active != hf->air_state_active) {
                    memset(hf->air_band, 0, sizeof(hf->air_band));
                    memset(hf->air_mean_square, 0, sizeof(hf->air_mean_square));
                    hf->air_state_active = air_active;
                }

                const float x[2] = {yl, yr};
                float band_a[2];
                float abs_a[2];
                /* Reuse A-band power for both spectral-flux metering and HF Presence. */
                float band_a_square[2] = {0.0f, 0.0f};
                float band_b[2] = {0.0f, 0.0f};
                float abs_b[2] = {0.0f, 0.0f};

                /* Keep per-channel A slow envelopes live because the Air gate
                 * uses them in both detector topologies. In stereo-linked mode,
                 * A-fast and B-fast/slow channel followers are redundant: their
                 * linked counterparts below are the active control signals. */
                /* On a topology transition, update the old channel followers
                 * once before seeding the new topology. In steady linked mode,
                 * these channel followers are skipped. */
                const bool hf_update_channel_followers =
                    !hf_v2_stereo_link ||
                    (hf->stereo_link_state != hf_v2_stereo_link);
                for (unsigned ch = 0; ch < 2; ++ch) {
                    band_a[ch] = biquad_process_sample(
                        x[ch], &character_filters.hf_band_a, &hf->band_a[ch]);
                    abs_a[ch] = fabsf(band_a[ch]);
                    if (air_active || hf_v2_spectral_flux)
                        band_a_square[ch] = band_a[ch] * band_a[ch];

                    if (hf_update_channel_followers) {
                        float alpha = (abs_a[ch] > hf->fast_env_a[ch])
                            ? character_filters.hf_fast_attack_alpha
                            : character_filters.hf_fast_release_alpha;
                        if (a_active) {
                            hf->fast_env_a[ch] += alpha *
                                (abs_a[ch] - hf->fast_env_a[ch]);
                        } else {
                            /* B-only mode keeps only the slow A sibling reference. */
                            hf->fast_env_a[ch] = 0.0f;
                        }
                    }

                    /* Per-channel slow A remains live for the independent Air gate. */
                    float alpha = (abs_a[ch] > hf->slow_env_a[ch])
                        ? character_filters.hf_slow_attack_alpha
                        : character_filters.hf_slow_release_alpha;
                    hf->slow_env_a[ch] += alpha *
                        (abs_a[ch] - hf->slow_env_a[ch]);

                    if (b_active) {
                        band_b[ch] = biquad_process_sample(
                            x[ch], &character_filters.hf_band_b, &hf->band_b[ch]);
                        abs_b[ch] = fabsf(band_b[ch]);
                        if (hf_update_channel_followers) {
                            alpha = (abs_b[ch] > hf->fast_env_b[ch])
                                ? character_filters.hf_fast_attack_alpha
                                : character_filters.hf_fast_release_alpha;
                            hf->fast_env_b[ch] += alpha *
                                (abs_b[ch] - hf->fast_env_b[ch]);
                            alpha = (abs_b[ch] > hf->slow_env_b[ch])
                                ? character_filters.hf_slow_attack_alpha
                                : character_filters.hf_slow_release_alpha;
                            hf->slow_env_b[ch] += alpha *
                                (abs_b[ch] - hf->slow_env_b[ch]);
                        }
                    }
                }

                if (hf->stereo_link_state != hf_v2_stereo_link) {
                    if (hf_v2_stereo_link) {
                        /* Entering linked mode: seed shared followers from live L/R state. */
                        hf->fast_env_a_link = fmaxf(hf->fast_env_a[0], hf->fast_env_a[1]);
                        hf->slow_env_a_link = fmaxf(hf->slow_env_a[0], hf->slow_env_a[1]);
                        hf->fast_env_b_link = fmaxf(hf->fast_env_b[0], hf->fast_env_b[1]);
                        hf->slow_env_b_link = fmaxf(hf->slow_env_b[0], hf->slow_env_b[1]);
                    } else {
                        /* Leaving linked mode: seed independent followers from the
                         * live shared values so the first unlinked block has no jump. */
                        hf->fast_env_a[0] = hf->fast_env_a[1] = hf->fast_env_a_link;
                        hf->fast_env_b[0] = hf->fast_env_b[1] = hf->fast_env_b_link;
                        hf->slow_env_b[0] = hf->slow_env_b[1] = hf->slow_env_b_link;
                    }
                    hf->stereo_link_state = hf_v2_stereo_link;
                }

                float transient_a_control[2] = {0.0f, 0.0f};
                float transient_b_control[2] = {0.0f, 0.0f};
                float hf_sib_guard[2] = {1.0f, 1.0f};
                if (hf_v2_stereo_link) {
                    const float abs_a_link = fmaxf(abs_a[0], abs_a[1]);
                    float alpha_link = (abs_a_link > hf->fast_env_a_link)
                        ? character_filters.hf_fast_attack_alpha
                        : character_filters.hf_fast_release_alpha;
                    if (a_active) {
                        hf->fast_env_a_link += alpha_link *
                            (abs_a_link - hf->fast_env_a_link);
                    } else {
                        hf->fast_env_a_link = 0.0f;
                    }
                    alpha_link = (abs_a_link > hf->slow_env_a_link)
                        ? character_filters.hf_slow_attack_alpha
                        : character_filters.hf_slow_release_alpha;
                    hf->slow_env_a_link += alpha_link *
                        (abs_a_link - hf->slow_env_a_link);

                    const float a_raw = a_active
                        ? clampf_local(
                            (hf->fast_env_a_link - 1.25f * hf->slow_env_a_link - 0.0006f) *
                                reciprocal_positive_approx(hf->fast_env_a_link + 0.0012f),
                            0.0f, 1.0f)
                        : 0.0f;
                    const float a_control = hf_v2_soft_decision
                        ? smoothstep01_bounded(a_raw) : a_raw;
                    transient_a_control[0] = a_control;
                    transient_a_control[1] = a_control;

                    if (b_active) {
                        const float abs_b_link = fmaxf(abs_b[0], abs_b[1]);
                        float alpha = (abs_b_link > hf->fast_env_b_link)
                            ? character_filters.hf_fast_attack_alpha
                            : character_filters.hf_fast_release_alpha;
                        hf->fast_env_b_link += alpha *
                            (abs_b_link - hf->fast_env_b_link);
                        alpha = (abs_b_link > hf->slow_env_b_link)
                            ? character_filters.hf_slow_attack_alpha
                            : character_filters.hf_slow_release_alpha;
                        hf->slow_env_b_link += alpha *
                            (abs_b_link - hf->slow_env_b_link);

                        const float numerator =
                            hf->fast_env_b_link - 1.30f * hf->slow_env_b_link - 0.0009f;
                        const float b_raw = numerator > 0.0f
                            ? clampf_local(
                                numerator * reciprocal_positive_approx(hf->fast_env_b_link + 0.0015f),
                                0.0f, 1.0f)
                            : 0.0f;
                        const float b_control = hf_v2_soft_decision
                            ? smoothstep01_bounded(b_raw) : b_raw;
                        transient_b_control[0] = b_control;
                        transient_b_control[1] = b_control;

                        /* Shared guard makes HF B's stereo image move as one. */
                        const float reference = hf->slow_env_a_link + 0.0005f;
                        if (hf->slow_env_b_link > 0.75f * reference) {
                            if (hf->slow_env_b_link >= 2.0f * reference) {
                                hf_sib_guard[0] = hf_sib_guard[1] = 0.65f;
                            } else {
                                const float position = clampf_local(
                                    (hf->slow_env_b_link * reciprocal_positive_approx(reference) - 0.75f) * 0.8f,
                                    0.0f, 1.0f);
                                const float shaped = hf_v2_soft_decision
                                    ? smoothstep01_bounded(position) : position;
                                hf_sib_guard[0] = hf_sib_guard[1] =
                                    1.0f - 0.35f * shaped;
                            }
                        }
                    }
                } else {
                    for (unsigned ch = 0; ch < 2; ++ch) {
                        const float a_raw = a_active
                            ? clampf_local(
                                (hf->fast_env_a[ch] - 1.25f * hf->slow_env_a[ch] - 0.0006f) *
                                    reciprocal_positive_approx(hf->fast_env_a[ch] + 0.0012f),
                                0.0f, 1.0f)
                            : 0.0f;
                        transient_a_control[ch] = hf_v2_soft_decision
                            ? smoothstep01_bounded(a_raw) : a_raw;

                        if (b_active) {
                            const float numerator =
                                hf->fast_env_b[ch] - 1.30f * hf->slow_env_b[ch] - 0.0009f;
                            const float b_raw = numerator > 0.0f
                                ? clampf_local(
                                    numerator * reciprocal_positive_approx(hf->fast_env_b[ch] + 0.0015f),
                                    0.0f, 1.0f)
                                : 0.0f;
                            transient_b_control[ch] = hf_v2_soft_decision
                                ? smoothstep01_bounded(b_raw) : b_raw;

                            /* Preserve the original per-channel sibling guard in L/R-local mode. */
                            const float reference = hf->slow_env_a[ch] + 0.0005f;
                            if (hf->slow_env_b[ch] > 0.75f * reference) {
                                if (hf->slow_env_b[ch] >= 2.0f * reference) {
                                    hf_sib_guard[ch] = 0.65f;
                                } else {
                                    const float position = clampf_local(
                                        (hf->slow_env_b[ch] * reciprocal_positive_approx(reference) - 0.75f) * 0.8f,
                                        0.0f, 1.0f);
                                    const float shaped = hf_v2_soft_decision
                                        ? smoothstep01_bounded(position) : position;
                                    hf_sib_guard[ch] = 1.0f - 0.35f * shaped;
                                }
                            }
                        }
                    }
                }

                const float flux_gate_a = hf_v2_spectral_flux
                    ? (0.70f + 0.30f * clampf_local(hf->flux_env_a, 0.0f, 1.0f))
                    : 1.0f;
                const float flux_gate_b = hf_v2_spectral_flux
                    ? (0.70f + 0.30f * clampf_local(hf->flux_env_b, 0.0f, 1.0f))
                    : 1.0f;

                /* Common per-frame gains: both channels share mix and flux gates. */
                const float hf_a_mix_gain = a_active
                    ? hf->mix_a * 0.09648f *
                        CHARACTER_HF_TRANSIENT_GAIN_MULTIPLIER * flux_gate_a : 0.0f;
                const float hf_b_mix_gain = b_active
                    ? hf->mix_b * 0.05925f *
                        CHARACTER_HF_TRANSIENT_GAIN_MULTIPLIER * flux_gate_b : 0.0f;

                if (hf_v2_spectral_flux) {
                    hf_block_power_a +=
                        band_a_square[0] + band_a_square[1];
                    if (b_active) {
                        hf_block_power_b += band_b[0] * band_b[0] +
                                            band_b[1] * band_b[1];
                    }
                }

                for (unsigned ch = 0; ch < 2; ++ch) {
                    float y = x[ch];
                    if (a_active) {
                        y += band_a[ch] * transient_a_control[ch] * hf_a_mix_gain;
                    }

                    if (air_active) {
                        const float band_a_power = band_a_square[ch];
                        hf->air_mean_square[ch] += character_filters.hf_air_alpha *
                            (band_a_power - hf->air_mean_square[ch]);
                        const float h2_residual = biquad_process_sample(
                            band_a_power - hf->air_mean_square[ch],
                            &character_filters.hf_air_band, &hf->air_band[ch]);
                        const float slow_source_envelope = hf->slow_env_a[ch];
                        const float source_envelope = a_active
                            ? (hf_v2_stereo_link ? hf->fast_env_a_link
                                                 : hf->fast_env_a[ch])
                            : slow_source_envelope;
                        const float air_gate = clampf_local(
                            (slow_source_envelope - 0.0015f) * 125.0f,
                            0.0f, 1.0f);
                        /* Normalize with the fast source envelope to avoid attack overshoot;
                         * the slower envelope above only controls the noise gate.
                         * This keeps the generated component approximately linear
                         * with programme level rather than quadratic. */
                        const float normalized_h2 = h2_residual *
                            reciprocal_positive_approx(source_envelope + 0.0020f);
                        const float bounded_h2 = clampf_local(
                            normalized_h2, -source_envelope, source_envelope);
                        const float air_harmonic = bounded_h2 *
                            current_air_harmonic * CHARACTER_HF_PRESENCE_GAIN * air_gate;
                        y += air_harmonic;
                        if (ch == 0) {
                            v8_p3_harmonic_l += air_harmonic;
                            v8_p3_hf_air_l += air_harmonic;
                        } else {
                            v8_p3_harmonic_r += air_harmonic;
                            v8_p3_hf_air_r += air_harmonic;
                        }
                    }

                    if (b_active) {
                        y += band_b[ch] * transient_b_control[ch] *
                            hf_sib_guard[ch] * hf_b_mix_gain;
                    }

                    if (ch == 0) yl = y;
                    else yr = y;
                }
            } else if (hf->history_active) {
                memset(hf, 0, sizeof(*hf));
            }

#if CONFIG_DSP_CHARACTER_PROFILE
            if (character_timing_active && hf_active) {
                character_stage_cycles[2] +=
                    (uint32_t)(esp_cpu_get_cycle_count() - hf_stage_start_cycles);
            }
#endif
        }

        /* P3 measures the combined core + HF Presence harmonic residual only.
         * HF A/B transient emphasis is intentionally excluded. */
        if (v8_p3_measure_active) {
            v8_p3_harmonic_energy +=
                v8_p3_harmonic_l * v8_p3_harmonic_l +
                v8_p3_harmonic_r * v8_p3_harmonic_r;
        }
        if (v8_p3_meter_enabled) {
            /* Core residual has already passed the production 80 Hz HPF.
             * Apply a meter-only 1.4 kHz LPF so numerator and dry denominator
             * cover the same 80-1400 Hz measurement band. */
            const float inband_harmonic_l = biquad_process_sample(
                v8_p3_core_harmonic_l, &character_filters.stage[1].input_lpf,
                &s_character_v8_inband_harmonic_lpf[0]);
            const float inband_harmonic_r = biquad_process_sample(
                v8_p3_core_harmonic_r, &character_filters.stage[1].input_lpf,
                &s_character_v8_inband_harmonic_lpf[1]);
            v8_p3_inband_harmonic_energy +=
                inband_harmonic_l * inband_harmonic_l +
                inband_harmonic_r * inband_harmonic_r;
            v8_p3_hf_air_energy +=
                v8_p3_hf_air_l * v8_p3_hf_air_l +
                v8_p3_hf_air_r * v8_p3_hf_air_r;
        }

        /* P3 applies one linked gain to generated harmonics only; dry and transient
         * components remain untouched. Gain is smoothly ramped across the block. */
        if (v8_p3_gain_active) {
            const float correction_gain = current_v8_p3_gain - 1.0f;
            yl += v8_p3_harmonic_l * correction_gain;
            yr += v8_p3_harmonic_r * correction_gain;
        }

        /*
         * ----------------------------------------------------
         * Fixed subsonic protection
         * ----------------------------------------------------
         * Applied after PEQ + Character and before master/limiter.
         * Both channels use identical coefficients and independent states.
         */
        yl = subsonic_hpf_process_sample(yl, 0U);
        yr = subsonic_hpf_process_sample(yr, 1U);

        if (loudness_active) {
            if (!s_output_state.filter_initialized[0]) {
                s_output_state.low_lp[0] = yl;
                s_output_state.filter_initialized[0] = true;
            }
            if (!s_output_state.filter_initialized[1]) {
                s_output_state.low_lp[1] = yr;
                s_output_state.filter_initialized[1] = true;
            }

            s_output_state.low_lp[0] += character_filters.loudness_low_alpha *
                (yl - s_output_state.low_lp[0]);
            s_output_state.low_lp[1] += character_filters.loudness_low_alpha *
                (yr - s_output_state.low_lp[1]);
            yl += s_output_state.low_lp[0] * (s_output_state.bass_gain - 1.0f);
            yr += s_output_state.low_lp[1] * (s_output_state.bass_gain - 1.0f);
        } else {
            s_output_state.filter_initialized[0] = false;
            s_output_state.filter_initialized[1] = false;
        }

        /*
         * ----------------------------------------------------
         * Preset master trim. AirPlay volume is applied after Stereo Spatial
         * by the final I2S output stage.
         * ----------------------------------------------------
         */
        s_output_state.master_gain = smooth_master_gain(
            s_output_state.master_gain, master_linear);
        yl *= s_output_state.master_gain;
        yr *= s_output_state.master_gain;


        if (float_out) {
            /* Defer peak control until after Spatial and AirPlay gain. */
            float_out[i * 2U] = yl;
            float_out[i * 2U + 1U] = yr;
        } else {
            /* Preserve the legacy PCM16 limiter and output range. */
            const float limiter_knee = 0.94f;
            const float limiter_range = 0.045f;
            const float stereo_peak = fmaxf(fabsf(yl), fabsf(yr));
            if (stereo_peak > limiter_knee) {
                const float over = stereo_peak - limiter_knee;
                const float limited_peak =
                    limiter_knee + over / (1.0f + over / limiter_range);
                const float linked_gain = limited_peak / stereo_peak;
                yl *= linked_gain;
                yr *= linked_gain;
            }
            yl = clampf_local(yl, -0.985f, 0.985f);
            yr = clampf_local(yr, -0.985f, 0.985f);
            out[i * 2U] = float_to_pcm16_rounded(yl);
            out[i * 2U + 1U] = float_to_pcm16_rounded(yr);
        }
    }

    /* Publish compact latest-block AHC diagnostics without per-sample atomics. */
    const float v8_p1_activity_avg = v8_p1_activity_count
        ? v8_p1_activity_sum / (float)v8_p1_activity_count : 0.0f;
    const float v8_p2_activity_avg = v8_p2_activity_count
        ? v8_p2_activity_sum / (float)v8_p2_activity_count : 0.0f;
    const float v8_p12_h2_cut_avg = v8_p12_cut_count
        ? v8_p12_h2_cut_sum / (float)v8_p12_cut_count : 0.0f;
    const float v8_p12_h3_cut_avg = v8_p12_cut_count
        ? v8_p12_h3_cut_sum / (float)v8_p12_cut_count : 0.0f;
    atomic_store_explicit(&s_character_v8_p1_activity_q,
        (uint32_t)(v8_p1_activity_avg * 1000.0f + 0.5f), memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_p2_activity_q,
        (uint32_t)(v8_p2_activity_avg * 1000.0f + 0.5f), memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_p12_h2_cut_q,
        (uint32_t)(v8_p12_h2_cut_avg * 1000.0f + 0.5f), memory_order_relaxed);
    atomic_store_explicit(&s_character_v8_p12_h3_cut_q,
        (uint32_t)(v8_p12_h3_cut_avg * 1000.0f + 0.5f), memory_order_relaxed);
    const float p3_applied_reduction = clampf_local(
        1.0f - cs->v8_p3_gain, 0.0f, 0.50f);
    atomic_store_explicit(&s_character_v8_p3_reduction_q,
        (uint32_t)(p3_applied_reduction * 1000.0f + 0.5f), memory_order_relaxed);

    /* P3 baseline/control statistics are block-rate, never calculated per sample. */
    if (v8_p3_measure_active && frames > 0U) {
        const float inv_sample_count = 1.0f / (2.0f * (float)frames);
        const float dry_rms = sqrtf(v8_p3_dry_energy * inv_sample_count);
        const float harmonic_rms = sqrtf(v8_p3_harmonic_energy * inv_sample_count);
        const float dry_alpha = (dry_rms > cs->v8_p3_dry_env) ? 0.30f : 0.08f;
        const float harmonic_alpha =
            (harmonic_rms > cs->v8_p3_harmonic_env) ? 0.30f : 0.08f;
        cs->v8_p3_dry_env += dry_alpha * (dry_rms - cs->v8_p3_dry_env);
        cs->v8_p3_harmonic_env += harmonic_alpha *
            (harmonic_rms - cs->v8_p3_harmonic_env);

        if (v8_p3_meter_enabled) {
            const float stage1_harmonic_rms =
                sqrtf(v8_p3_stage_harmonic_energy[0] * inv_sample_count);
            const float stage1_dry_rms =
                sqrtf(v8_p3_stage_dry_energy[0] * inv_sample_count);
            const float stage1_h2_rms =
                sqrtf(v8_p3_stage_h2_energy[0] * inv_sample_count);
            const float stage1_h3_rms =
                sqrtf(v8_p3_stage_h3_energy[0] * inv_sample_count);
            const float stage2_h2_rms =
                sqrtf(v8_p3_stage_h2_energy[1] * inv_sample_count);
            const float stage2_h3_rms =
                sqrtf(v8_p3_stage_h3_energy[1] * inv_sample_count);
            const float stage2_harmonic_rms =
                sqrtf(v8_p3_stage_harmonic_energy[1] * inv_sample_count);
            const float stage2_dry_rms =
                sqrtf(v8_p3_stage_dry_energy[1] * inv_sample_count);
            const float hf_pre_character_source_rms =
                sqrtf(v8_p3_hf_pre_character_source_energy * inv_sample_count);
            const float hf_character_component_rms =
                sqrtf(v8_p3_hf_character_component_energy * inv_sample_count);
            const float hf_air_source_rms =
                sqrtf(v8_p3_hf_air_source_energy * inv_sample_count);
            const float hf_air_harmonic_rms =
                sqrtf(v8_p3_hf_air_energy * inv_sample_count);
            const float inband_dry_rms =
                sqrtf(v8_p3_inband_dry_energy * inv_sample_count);
            const float inband_harmonic_rms =
                sqrtf(v8_p3_inband_harmonic_energy * inv_sample_count);
            const float stage1_dry_alpha =
                (stage1_dry_rms > cs->v8_p3_stage1_dry_env) ? 0.30f : 0.08f;
            const float stage1_harmonic_alpha =
                (stage1_harmonic_rms > cs->v8_p3_stage1_harmonic_env) ? 0.30f : 0.08f;
            const float stage2_dry_alpha =
                (stage2_dry_rms > cs->v8_p3_stage2_dry_env) ? 0.30f : 0.08f;
            const float stage2_harmonic_alpha =
                (stage2_harmonic_rms > cs->v8_p3_stage2_harmonic_env) ? 0.30f : 0.08f;
            const float stage1_h2_alpha =
                (stage1_h2_rms > cs->v8_p3_stage1_h2_env) ? 0.30f : 0.08f;
            const float stage1_h3_alpha =
                (stage1_h3_rms > cs->v8_p3_stage1_h3_env) ? 0.30f : 0.08f;
            const float stage2_h2_alpha =
                (stage2_h2_rms > cs->v8_p3_stage2_h2_env) ? 0.30f : 0.08f;
            const float stage2_h3_alpha =
                (stage2_h3_rms > cs->v8_p3_stage2_h3_env) ? 0.30f : 0.08f;
            const float hf_air_alpha =
                (hf_air_harmonic_rms > cs->v8_p3_hf_air_harmonic_env) ? 0.30f : 0.08f;
            const float hf_air_source_alpha =
                (hf_air_source_rms > cs->v8_p3_hf_air_source_env) ? 0.30f : 0.08f;
            const float hf_pre_character_alpha =
                (hf_pre_character_source_rms > cs->v8_p3_hf_pre_character_source_env)
                    ? 0.30f : 0.08f;
            const float hf_character_component_alpha =
                (hf_character_component_rms > cs->v8_p3_hf_character_component_env)
                    ? 0.30f : 0.08f;
            const float inband_dry_alpha =
                (inband_dry_rms > cs->v8_p3_inband_dry_env) ? 0.30f : 0.08f;
            const float inband_harmonic_alpha =
                (inband_harmonic_rms > cs->v8_p3_inband_harmonic_env) ? 0.30f : 0.08f;
            cs->v8_p3_stage1_harmonic_env += stage1_harmonic_alpha *
                (stage1_harmonic_rms - cs->v8_p3_stage1_harmonic_env);
            cs->v8_p3_stage1_dry_env += stage1_dry_alpha *
                (stage1_dry_rms - cs->v8_p3_stage1_dry_env);
            cs->v8_p3_stage2_harmonic_env += stage2_harmonic_alpha *
                (stage2_harmonic_rms - cs->v8_p3_stage2_harmonic_env);
            cs->v8_p3_stage2_dry_env += stage2_dry_alpha *
                (stage2_dry_rms - cs->v8_p3_stage2_dry_env);
            cs->v8_p3_stage1_h2_env += stage1_h2_alpha *
                (stage1_h2_rms - cs->v8_p3_stage1_h2_env);
            cs->v8_p3_stage1_h3_env += stage1_h3_alpha *
                (stage1_h3_rms - cs->v8_p3_stage1_h3_env);
            cs->v8_p3_stage2_h2_env += stage2_h2_alpha *
                (stage2_h2_rms - cs->v8_p3_stage2_h2_env);
            cs->v8_p3_stage2_h3_env += stage2_h3_alpha *
                (stage2_h3_rms - cs->v8_p3_stage2_h3_env);
            cs->v8_p3_hf_air_harmonic_env += hf_air_alpha *
                (hf_air_harmonic_rms - cs->v8_p3_hf_air_harmonic_env);
            cs->v8_p3_hf_air_source_env += hf_air_source_alpha *
                (hf_air_source_rms - cs->v8_p3_hf_air_source_env);
            cs->v8_p3_hf_pre_character_source_env += hf_pre_character_alpha *
                (hf_pre_character_source_rms - cs->v8_p3_hf_pre_character_source_env);
            cs->v8_p3_hf_character_component_env += hf_character_component_alpha *
                (hf_character_component_rms - cs->v8_p3_hf_character_component_env);
            cs->v8_p3_inband_dry_env += inband_dry_alpha *
                (inband_dry_rms - cs->v8_p3_inband_dry_env);
            cs->v8_p3_inband_harmonic_env += inband_harmonic_alpha *
                (inband_harmonic_rms - cs->v8_p3_inband_harmonic_env);
            const float stage1_ratio = (cs->v8_p3_stage1_dry_env > 1.0e-6f)
                ? cs->v8_p3_stage1_harmonic_env / cs->v8_p3_stage1_dry_env : 0.0f;
            const float stage2_ratio = (cs->v8_p3_stage2_dry_env > 1.0e-6f)
                ? cs->v8_p3_stage2_harmonic_env / cs->v8_p3_stage2_dry_env : 0.0f;
            const float inband_ratio = (cs->v8_p3_inband_dry_env > 1.0e-6f)
                ? cs->v8_p3_inband_harmonic_env / cs->v8_p3_inband_dry_env : 0.0f;
            const float hf_air_ratio = (cs->v8_p3_hf_air_source_env > 1.0e-6f)
                ? cs->v8_p3_hf_air_harmonic_env / cs->v8_p3_hf_air_source_env : 0.0f;
            const float hf_character_to_pre_ratio =
                (cs->v8_p3_hf_pre_character_source_env > 1.0e-6f)
                    ? cs->v8_p3_hf_character_component_env /
                      cs->v8_p3_hf_pre_character_source_env : 0.0f;
            const float hf_post_to_pre_ratio =
                (cs->v8_p3_hf_pre_character_source_env > 1.0e-6f)
                    ? cs->v8_p3_hf_air_source_env /
                      cs->v8_p3_hf_pre_character_source_env : 0.0f;
            atomic_store_explicit(&s_character_v8_stage1_source_rms_q,
                character_v8_metric_to_q(cs->v8_p3_stage1_dry_env),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_stage1_rms_q,
                character_v8_metric_to_q(cs->v8_p3_stage1_harmonic_env),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_stage1_h2_rms_q,
                character_v8_metric_to_q(cs->v8_p3_stage1_h2_env),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_stage1_h3_rms_q,
                character_v8_metric_to_q(cs->v8_p3_stage1_h3_env),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_stage1_ratio_q,
                character_v8_metric_to_q(stage1_ratio), memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_stage2_source_rms_q,
                character_v8_metric_to_q(cs->v8_p3_stage2_dry_env),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_stage2_rms_q,
                character_v8_metric_to_q(cs->v8_p3_stage2_harmonic_env),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_stage2_h2_rms_q,
                character_v8_metric_to_q(cs->v8_p3_stage2_h2_env),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_stage2_h3_rms_q,
                character_v8_metric_to_q(cs->v8_p3_stage2_h3_env),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_stage2_ratio_q,
                character_v8_metric_to_q(stage2_ratio), memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_hf_pre_character_source_rms_q,
                character_v8_metric_to_q(cs->v8_p3_hf_pre_character_source_env),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_hf_character_component_rms_q,
                character_v8_metric_to_q(cs->v8_p3_hf_character_component_env),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_hf_character_to_pre_ratio_q,
                character_v8_metric_to_q(hf_character_to_pre_ratio),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_hf_post_to_pre_ratio_q,
                character_v8_metric_to_q(hf_post_to_pre_ratio),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_hf_air_source_rms_q,
                character_v8_metric_to_q(cs->v8_p3_hf_air_source_env),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_hf_air_rms_q,
                character_v8_metric_to_q(cs->v8_p3_hf_air_harmonic_env),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_hf_air_ratio_q,
                character_v8_metric_to_q(hf_air_ratio), memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_inband_dry_rms_q,
                character_v8_metric_to_q(cs->v8_p3_inband_dry_env),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_inband_harmonic_rms_q,
                character_v8_metric_to_q(cs->v8_p3_inband_harmonic_env),
                memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_inband_ratio_q,
                character_v8_metric_to_q(inband_ratio), memory_order_relaxed);
            /* Report the same smoothed envelopes used by the P3 controller.
             * This makes the meter stable and keeps its ratio consistent with
             * the control decision instead of exposing one noisy PCM block. */
            const float meter_dry_rms = cs->v8_p3_dry_env;
            const float meter_harmonic_rms = cs->v8_p3_harmonic_env;
            const float harmonic_ratio = (meter_dry_rms > 1.0e-6f)
                ? meter_harmonic_rms / meter_dry_rms : 0.0f;
            atomic_store_explicit(&s_character_v8_p3_dry_rms_q,
                                  character_v8_metric_to_q(meter_dry_rms),
                                  memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_p3_harmonic_rms_q,
                                  character_v8_metric_to_q(meter_harmonic_rms),
                                  memory_order_relaxed);
            atomic_store_explicit(&s_character_v8_p3_ratio_q,
                                  character_v8_metric_to_q(harmonic_ratio),
                                  memory_order_relaxed);
            atomic_fetch_add_explicit(&s_character_v8_p3_meter_blocks, 1U,
                                      memory_order_relaxed);
        }
    }

    /*
     * Reduced spectral-flux proxy: positive change in stereo sub-band mean
     * square between adjacent 352-frame blocks. The smoothed result gates
     * the next block, adding no FFT, allocation or extra sample-rate filter.
     */
    if (hf_v2_spectral_flux && frames > 0U) {
        const float block_seconds = (float)frames / DSP_SAMPLE_RATE_HZ;
        const float flux_alpha = 1.0f - expf(-block_seconds / 0.024f);
        const float mean_a = hf_block_power_a / (2.0f * (float)frames);
        const float mean_b = hf_block_power_b / (2.0f * (float)frames);
        const float flux_a = (mean_a > s_character_hf_state.prev_block_power_a)
            ? clampf_local(
                (mean_a - s_character_hf_state.prev_block_power_a) /
                    (s_character_hf_state.prev_block_power_a + 0.000001f),
                0.0f, 1.0f)
            : 0.0f;
        const float flux_b = (mean_b > s_character_hf_state.prev_block_power_b)
            ? clampf_local(
                (mean_b - s_character_hf_state.prev_block_power_b) /
                    (s_character_hf_state.prev_block_power_b + 0.000001f),
                0.0f, 1.0f)
            : 0.0f;
        s_character_hf_state.flux_env_a += flux_alpha *
            (flux_a - s_character_hf_state.flux_env_a);
        s_character_hf_state.flux_env_b += flux_alpha *
            (flux_b - s_character_hf_state.flux_env_b);
        s_character_hf_state.prev_block_power_a = mean_a;
        s_character_hf_state.prev_block_power_b = mean_b;
    } else if (!hf_v2_spectral_flux) {
        s_character_hf_state.flux_env_a = 1.0f;
        s_character_hf_state.flux_env_b = 1.0f;
        s_character_hf_state.prev_block_power_a = 0.0f;
        s_character_hf_state.prev_block_power_b = 0.0f;
    }


    if (fabsf(target_loudness_bass - 1.0f) < 0.0001f &&
        fabsf(s_output_state.bass_gain - 1.0f) < 0.0002f) {
        s_output_state.bass_gain = 1.0f;
        s_output_state.filter_initialized[0] = false;
        s_output_state.filter_initialized[1] = false;
    }

#if CONFIG_DSP_CHARACTER_PROFILE
    if (character_timing_active &&
        (character_enabled || character_hf_a_requested || character_hf_b_requested)) {
        const uint32_t cpu_mhz =
            (CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ > 0)
            ? CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ : 240U;

        for (unsigned stage = 0; stage < DSP_CHARACTER_DIAG_SLOTS; ++stage) {
            const uint32_t elapsed_us = character_stage_cycles[stage] / cpu_mhz;
            atomic_fetch_add_explicit(
                &s_character_diag_stage_total_us[stage],
                elapsed_us,
                memory_order_relaxed);

            uint32_t previous_max = atomic_load_explicit(
                &s_character_diag_stage_max_us[stage],
                memory_order_relaxed);
            while (elapsed_us > previous_max &&
                   !atomic_compare_exchange_weak_explicit(
                       &s_character_diag_stage_max_us[stage],
                       &previous_max,
                       elapsed_us,
                       memory_order_relaxed,
                       memory_order_relaxed)) {
            }
        }
        atomic_fetch_add_explicit(
            &s_character_diag_blocks, 1U, memory_order_relaxed);
    }
#endif

    *out_len = float_out ? frames * 2U * sizeof(float) : len_bytes;
    return float_out
        ? (const uint8_t *)float_out
        : (pcm_out ? pcm_out : s_scratch);
}

/* Compatibility API: retain the original non-mutating scratch-buffer path. */
const uint8_t *dsp_engine_process(
    const uint8_t *pcm_in,
    size_t len_bytes,
    size_t *out_len)
{
    return dsp_engine_process_internal(
        pcm_in, NULL, NULL, len_bytes, out_len);
}

/* Real-time pipeline API: process the writable DSP-ring frame in-place. */
void dsp_engine_process_inplace(
    uint8_t *pcm,
    size_t len_bytes)
{
    size_t out_len = len_bytes;
    (void)dsp_engine_process_internal(
        pcm, pcm, NULL, len_bytes, &out_len);
}

/*
 * Expand each PCM16 stereo frame to float32 in the same preallocated DSP-ring
 * slot. Internal failures fall back to a format-safe PCM16->float conversion.
 */
esp_err_t dsp_engine_process_f32_inplace(
    uint8_t *buffer,
    size_t input_len_bytes,
    size_t output_capacity_bytes,
    size_t *output_len_bytes)
{
    if (!buffer || !output_len_bytes ||
        input_len_bytes < 4U || (input_len_bytes & 0x03U) != 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    const size_t frames = input_len_bytes / 4U;
    const size_t required = frames * 2U * sizeof(float);
    *output_len_bytes = 0U;

    if (frames > DSP_MAX_FRAMES || required > output_capacity_bytes) {
        return ESP_ERR_INVALID_SIZE;
    }

    size_t processed_len = input_len_bytes;
    const uint8_t *result = dsp_engine_process_internal(
        buffer, NULL, s_float_output, input_len_bytes, &processed_len);

    if (result != (const uint8_t *)s_float_output || processed_len != required) {
        const int16_t *input = (const int16_t *)(const void *)buffer;
        for (size_t sample = 0; sample < frames * 2U; ++sample) {
            s_float_output[sample] =
                (float)input[sample] * (1.0f / 32768.0f);
        }
    }

    memcpy(buffer, s_float_output, required);
    *output_len_bytes = required;
    return ESP_OK;
}