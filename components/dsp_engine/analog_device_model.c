/*
 * V9.1 Analog Device Models
 *
 * Topology-inspired, reduced behavioral models for 44.1 kHz stereo PCM.
 * These are intentionally not claimed to be exact models of a particular
 * commercial preamp or a measured tube/semiconductor sample. Each model has
 * independent coupling response, nonlinear transfer, level dependence,
 * overload knee and recovery behavior.
 *
 * Audio path rules:
 * - all state is owned by the single DSP audio task;
 * - no allocation, locks, NVS access, transcendental calls or atomics per sample;
 * - model changes crossfade over 10 ms;
 * - model output is unity-referenced at small signal levels.
 */

#include "analog_device_model.h"

#include <math.h>
#include <string.h>

#define ANALOG_MODEL_SAMPLE_RATE_HZ 44100.0f
#define ANALOG_MODEL_SWITCH_FADE_SAMPLES 441U

typedef struct {
    float input_gain;
    float output_gain;
    float h2;
    float h3;
    float sag_amount;
    float source_degeneration;
    float harmonic_blend;
    float positive_knee;
    float negative_knee;
    float clip_range;
    float coupling_hz;
    float bandwidth_hz;
    float envelope_attack_ms;
    float envelope_release_ms;
    float dc_block_hz;
} analog_model_design_t;

typedef struct {
    float coupling_x;
    float coupling_y;
    float bandwidth_y;
    float mean_square;
    float previous_driven;
    float previous_mean_square;
    float previous_h2;
    float previous_h3;
    bool antiderivative_valid;
    float dc_x;
    float dc_y;
} analog_model_channel_state_t;

typedef struct {
    float coupling_a;
    float bandwidth_alpha;
    float envelope_attack_alpha;
    float envelope_release_alpha;
    float dc_a;
} analog_model_coefficients_t;

/*
 * Relative voicing targets, not measured specifications:
 *
 * ECC83: asymmetric common-cathode voltage-gain stage, H2 forward, soft
 * overload and a slower supply/bias recovery.
 * ECC82: cathode-follower buffer, near-unity gain, low nonlinear contribution,
 * broad bandwidth and very mild overload.
 * JFET: single-ended Class-A common-source line stage, stronger H2/H3 mixture
 * and moderate source-degeneration compression.
 * NE5532: closed-loop feedback line stage, very low normal-level distortion,
 * high overload threshold and fast recovery.
 * BJT: single-ended Class-A transistor gain stage, mixed H2/H3 and a firmer
 * asymmetric knee than the triode model.
 */
static const analog_model_design_t s_design[DSP_ANALOG_DEVICE_MAX] = {
    [DSP_ANALOG_DEVICE_LEGACY_CHARACTER] = {
        .input_gain = 1.0f, .output_gain = 1.0f
    },
    [DSP_ANALOG_DEVICE_ECC83_TRIODE] = {
        .input_gain = 1.18f, .output_gain = 0.8474576f,
        .h2 = 0.245f, .h3 = -0.055f, .sag_amount = 0.17f,
        .source_degeneration = 0.0f, .harmonic_blend = 1.0f,
        .positive_knee = 0.82f, .negative_knee = 0.69f,
        .clip_range = 0.23f, .coupling_hz = 8.0f,
        .bandwidth_hz = 20500.0f,
        .envelope_attack_ms = 3.0f, .envelope_release_ms = 95.0f,
        .dc_block_hz = 4.0f
    },
    [DSP_ANALOG_DEVICE_ECC82_CATHODE_FOLLOWER] = {
        .input_gain = 1.035f, .output_gain = 0.9661836f,
        .h2 = 0.032f, .h3 = 0.010f, .sag_amount = 0.015f,
        .source_degeneration = 0.0f, .harmonic_blend = 0.28f,
        .positive_knee = 0.98f, .negative_knee = 0.96f,
        .clip_range = 0.42f, .coupling_hz = 5.0f,
        .bandwidth_hz = 32000.0f,
        .envelope_attack_ms = 1.0f, .envelope_release_ms = 32.0f,
        .dc_block_hz = 3.0f
    },
    [DSP_ANALOG_DEVICE_JFET_CLASS_A] = {
        .input_gain = 1.13f, .output_gain = 0.8849558f,
        .h2 = 0.105f, .h3 = 0.165f, .sag_amount = 0.025f,
        .source_degeneration = 0.22f, .harmonic_blend = 1.0f,
        .positive_knee = 0.91f, .negative_knee = 0.79f,
        .clip_range = 0.29f, .coupling_hz = 11.0f,
        .bandwidth_hz = 24500.0f,
        .envelope_attack_ms = 2.0f, .envelope_release_ms = 72.0f,
        .dc_block_hz = 4.0f
    },
    [DSP_ANALOG_DEVICE_NE5532_FEEDBACK] = {
        .input_gain = 1.0f, .output_gain = 1.0f,
        .h2 = 0.0020f, .h3 = 0.0015f, .sag_amount = 0.002f,
        .source_degeneration = 0.0f, .harmonic_blend = 1.0f,
        .positive_knee = 1.08f, .negative_knee = 1.08f,
        .clip_range = 0.16f, .coupling_hz = 2.0f,
        .bandwidth_hz = 38000.0f,
        .envelope_attack_ms = 0.20f, .envelope_release_ms = 8.0f,
        .dc_block_hz = 2.0f
    },
    [DSP_ANALOG_DEVICE_BJT_CLASS_A] = {
        .input_gain = 1.10f, .output_gain = 0.9090909f,
        .h2 = 0.070f, .h3 = 0.125f, .sag_amount = 0.045f,
        .source_degeneration = 0.06f, .harmonic_blend = 1.0f,
        .positive_knee = 0.90f, .negative_knee = 0.83f,
        .clip_range = 0.22f, .coupling_hz = 9.0f,
        .bandwidth_hz = 27000.0f,
        .envelope_attack_ms = 1.5f, .envelope_release_ms = 60.0f,
        .dc_block_hz = 4.0f
    }
};

static analog_model_coefficients_t s_coefficients[DSP_ANALOG_DEVICE_MAX];
static analog_model_channel_state_t
    s_state[DSP_ANALOG_DEVICE_MAX][2];

static dsp_analog_device_model_t s_active_model =
    DSP_ANALOG_DEVICE_LEGACY_CHARACTER;
static dsp_analog_device_model_t s_previous_model =
    DSP_ANALOG_DEVICE_LEGACY_CHARACTER;
static uint32_t s_fade_remaining = ANALOG_MODEL_SWITCH_FADE_SAMPLES;
static bool s_initialized;

static float time_alpha(float time_ms)
{
    if (time_ms <= 0.0f)
        return 1.0f;
    return 1.0f - expf(
        -1.0f / (time_ms * 0.001f * ANALOG_MODEL_SAMPLE_RATE_HZ));
}

static float clamp01(float value)
{
    if (value < 0.0f) return 0.0f;
    if (value > 1.0f) return 1.0f;
    return value;
}

static float soft_clip_asymmetric(
    float value,
    float positive_knee,
    float negative_knee,
    float range)
{
    if (value > positive_knee) {
        const float over = value - positive_knee;
        return positive_knee + over / (1.0f + over / range);
    }

    if (value < -negative_knee) {
        const float over = -value - negative_knee;
        return -(negative_knee + over / (1.0f + over / range));
    }

    return value;
}

void analog_device_model_reset(void)
{
    memset(s_state, 0, sizeof(s_state));
    s_previous_model = s_active_model;
    s_fade_remaining = ANALOG_MODEL_SWITCH_FADE_SAMPLES;
}

void analog_device_model_init(void)
{
    memset(s_coefficients, 0, sizeof(s_coefficients));
    memset(s_state, 0, sizeof(s_state));

    for (unsigned model = 1U; model < DSP_ANALOG_DEVICE_MAX; ++model) {
        const analog_model_design_t *design = &s_design[model];
        analog_model_coefficients_t *coeff = &s_coefficients[model];

        coeff->coupling_a = expf(
            -2.0f * (float)M_PI * design->coupling_hz /
            ANALOG_MODEL_SAMPLE_RATE_HZ);
        coeff->bandwidth_alpha = 1.0f - expf(
            -2.0f * (float)M_PI * design->bandwidth_hz /
            ANALOG_MODEL_SAMPLE_RATE_HZ);
        coeff->envelope_attack_alpha = time_alpha(design->envelope_attack_ms);
        coeff->envelope_release_alpha = time_alpha(design->envelope_release_ms);
        coeff->dc_a = expf(
            -2.0f * (float)M_PI * design->dc_block_hz /
            ANALOG_MODEL_SAMPLE_RATE_HZ);
    }

    s_active_model = DSP_ANALOG_DEVICE_LEGACY_CHARACTER;
    s_previous_model = DSP_ANALOG_DEVICE_LEGACY_CHARACTER;
    s_fade_remaining = ANALOG_MODEL_SWITCH_FADE_SAMPLES;
    s_initialized = true;
}

static float process_model_sample(
    dsp_analog_device_model_t model,
    unsigned channel,
    float input)
{
    if (model <= DSP_ANALOG_DEVICE_LEGACY_CHARACTER ||
        model >= DSP_ANALOG_DEVICE_MAX) {
        return input;
    }

    const analog_model_design_t *design = &s_design[model];
    const analog_model_coefficients_t *coeff = &s_coefficients[model];
    analog_model_channel_state_t *state = &s_state[model][channel];

    /* Input coupling capacitor: first-order high-pass. */
    const float coupled = coeff->coupling_a *
        (state->coupling_y + input - state->coupling_x);
    state->coupling_x = input;
    state->coupling_y = coupled;

    /* Device/topology-specific high-frequency pole. */
    state->bandwidth_y += coeff->bandwidth_alpha *
        (coupled - state->bandwidth_y);
    const float band = state->bandwidth_y;

    /* Mean-square detector supplies level-dependent bias/supply behavior. */
    const float power = band * band;
    const float env_alpha = (power > state->mean_square)
        ? coeff->envelope_attack_alpha
        : coeff->envelope_release_alpha;
    state->mean_square += env_alpha * (power - state->mean_square);

    const float level = clamp01(sqrtf(state->mean_square) * 1.8f);
    const float sag_gain = 1.0f - design->sag_amount * level;

    /*
     * Topology-specific slow gain behavior:
     * - triode/BJT: supply or bias movement;
     * - JFET: source degeneration behaves as local negative feedback;
     * - cathode follower/op-amp: very small level-dependent gain movement.
     * The detector is envelope-rate, not an audio-rate waveshaper.
     */
    const float source_feedback_gain =
        1.0f / (1.0f + design->source_degeneration * level);
    const float stage_gain =
        design->input_gain * sag_gain * source_feedback_gain;
    const float driven = band * stage_gain;
    const float driven_mean_square =
        state->mean_square * stage_gain * stage_gain;

    /* Different models have different H2/H3 balance and level response. */
    const float h2_scale = design->h2 * (0.55f + 0.45f * level);
    const float h3_scale = design->h3 * (0.45f + 0.55f * level);

    /*
     * First-order ADAA for the centered polynomial core. This reduces alias
     * energy from H2/H3 generation. Slowly varying envelope/gain values are
     * averaged between adjacent samples; the overload knee below remains a
     * separate bounded stage and is validated independently.
     */
    float shaped;
    if (!state->antiderivative_valid) {
        const float driven2 = driven * driven;
        const float driven3 = driven2 * driven;
        shaped = driven +
            h2_scale * (driven2 - driven_mean_square) +
            h3_scale * (driven3 - 1.5f * driven_mean_square * driven);
        state->antiderivative_valid = true;
    } else {
        const float previous = state->previous_driven;
        const float mean_square = 0.5f *
            (driven_mean_square + state->previous_mean_square);
        const float h2 = 0.5f * (h2_scale + state->previous_h2);
        const float h3 = 0.5f * (h3_scale + state->previous_h3);
        const float x2 = driven * driven;
        const float p2 = previous * previous;
        const float x3 = x2 * driven;
        const float p3 = p2 * previous;
        const float divided_x3 =
            (x2 + driven * previous + p2) * (1.0f / 3.0f);
        const float divided_x4 =
            (x3 + x2 * previous + driven * p2 + p3) * 0.25f;

        shaped = 0.5f * (driven + previous) +
            h2 * (divided_x3 - mean_square) +
            h3 * (divided_x4 -
                0.75f * mean_square * (driven + previous));
    }

    state->previous_driven = driven;
    state->previous_mean_square = driven_mean_square;
    state->previous_h2 = h2_scale;
    state->previous_h3 = h3_scale;

    /*
     * Cathode-follower voltage gain is intentionally close to unity:
     * preserve the dry waveform and use only a small fraction of the
     * nonlinear residual. Other models retain their full topology-specific
     * transfer curve.
     */
    shaped = driven + design->harmonic_blend * (shaped - driven);

    /* Distinct asymmetric or symmetric overload knees by topology. */
    shaped = soft_clip_asymmetric(
        shaped,
        design->positive_knee,
        design->negative_knee,
        design->clip_range);

    /* Output coupling removes residual DC introduced by asymmetric transfer. */
    const float dc_blocked = shaped - state->dc_x +
        coeff->dc_a * state->dc_y;
    state->dc_x = shaped;
    state->dc_y = dc_blocked;

    return dc_blocked * design->output_gain;
}

void analog_device_model_process_frame(
    dsp_analog_device_model_t model,
    float *left,
    float *right)
{
    if (!left || !right)
        return;

    if (!s_initialized)
        analog_device_model_init();

    if (model < DSP_ANALOG_DEVICE_LEGACY_CHARACTER ||
        model >= DSP_ANALOG_DEVICE_MAX) {
        model = DSP_ANALOG_DEVICE_LEGACY_CHARACTER;
    }

    if (model != s_active_model) {
        s_previous_model = s_active_model;
        s_active_model = model;
        memset(s_state[model], 0, sizeof(s_state[model]));
        s_fade_remaining = 0U;
    }

    if (s_fade_remaining >= ANALOG_MODEL_SWITCH_FADE_SAMPLES) {
        *left = process_model_sample(model, 0U, *left);
        *right = process_model_sample(model, 1U, *right);
        return;
    }

    const float old_left = process_model_sample(
        s_previous_model, 0U, *left);
    const float old_right = process_model_sample(
        s_previous_model, 1U, *right);
    const float new_left = process_model_sample(
        s_active_model, 0U, *left);
    const float new_right = process_model_sample(
        s_active_model, 1U, *right);

    const float mix = (float)(s_fade_remaining + 1U) /
        (float)ANALOG_MODEL_SWITCH_FADE_SAMPLES;
    *left = old_left + (new_left - old_left) * mix;
    *right = old_right + (new_right - old_right) * mix;

    s_fade_remaining++;
    if (s_fade_remaining >= ANALOG_MODEL_SWITCH_FADE_SAMPLES) {
        s_fade_remaining = ANALOG_MODEL_SWITCH_FADE_SAMPLES;
        s_previous_model = s_active_model;
    }
}
