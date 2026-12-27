/*
 * V9.1 Analog Device Models — circuit-derived ECC83 and JFET stages.
 *
 * The nonlinear transfer tables are generated offline from:
 *   - ECC83 common-cathode Koren plate-current model + B+/Ra/Rk load line.
 *   - 2N5457 nominal Shockley model + RD/RS load line and real source feedback.
 *
 * Runtime uses first-order ADAA over each table's precomputed antiderivative.
 * No iterative circuit solve, allocation, lock, NVS, logging, pow/exp/sqrt or
 * envelope-controlled pseudo-feedback is performed in the sample loop.
 *
 * These are explicit reference-circuit models, not a calibration of a
 * particular physical tube/JFET. See V9.1_ANALOG_DEVICE_MODEL_DEVELOPMENT_STANDARD.md.
 */

#include "analog_device_model.h"
#include "analog_device_model_tables.h"

#include <math.h>
#include <string.h>

#define ANALOG_MODEL_SWITCH_FADE_SAMPLES 441U
#define ANALOG_MODEL_ADAA_EPSILON 1.0e-5f

typedef struct {
    float previous_input;
    bool previous_valid;
} analog_model_channel_state_t;

static analog_model_channel_state_t
    s_state[DSP_ANALOG_DEVICE_MAX][2];

static dsp_analog_device_model_t s_active_model =
    DSP_ANALOG_DEVICE_NATURAL;
static dsp_analog_device_model_t s_previous_model =
    DSP_ANALOG_DEVICE_NATURAL;
static uint32_t s_fade_remaining = ANALOG_MODEL_SWITCH_FADE_SAMPLES;
static bool s_initialized;

static inline float lut_lookup(const float *table, float input)
{
    if (input <= ANALOG_MODEL_LUT_MIN)
        return table[0];
    if (input >= ANALOG_MODEL_LUT_MAX)
        return table[ANALOG_MODEL_LUT_POINTS - 1U];

    const float position =
        (input - ANALOG_MODEL_LUT_MIN) * ANALOG_MODEL_LUT_SCALE;
    const uint32_t index = (uint32_t)position;
    const float fraction = position - (float)index;

    return table[index] +
        fraction * (table[index + 1U] - table[index]);
}

static inline void model_tables(
    dsp_analog_device_model_t model,
    const float **transfer,
    const float **antiderivative)
{
    if (model == DSP_ANALOG_DEVICE_ECC83_TRIODE) {
        *transfer = s_triode_f;
        *antiderivative = s_triode_a;
    } else {
        *transfer = s_jfet_f;
        *antiderivative = s_jfet_a;
    }
}

static inline float process_nonlinear_sample(
    dsp_analog_device_model_t model,
    unsigned channel,
    float input)
{
    if (model == DSP_ANALOG_DEVICE_NATURAL)
        return input;

    if (input > ANALOG_MODEL_LUT_MAX)
        input = ANALOG_MODEL_LUT_MAX;
    else if (input < ANALOG_MODEL_LUT_MIN)
        input = ANALOG_MODEL_LUT_MIN;
    else if (!(input == input))
        input = 0.0f;

    const float *transfer;
    const float *antiderivative;
    model_tables(model, &transfer, &antiderivative);

    analog_model_channel_state_t *state = &s_state[model][channel];

    if (!state->previous_valid) {
        state->previous_input = input;
        state->previous_valid = true;
        return lut_lookup(transfer, input);
    }

    const float previous = state->previous_input;
    const float delta = input - previous;
    const float midpoint = 0.5f * (input + previous);
    float output;

    if (fabsf(delta) < ANALOG_MODEL_ADAA_EPSILON) {
        output = lut_lookup(transfer, midpoint);
    } else {
        const float area_now = lut_lookup(antiderivative, input);
        const float area_previous =
            lut_lookup(antiderivative, previous);
        output = (area_now - area_previous) / delta;
    }

    state->previous_input = input;
    return output;
}

void analog_device_model_reset(void)
{
    memset(s_state, 0, sizeof(s_state));
    s_previous_model = s_active_model;
    s_fade_remaining = ANALOG_MODEL_SWITCH_FADE_SAMPLES;
}

void analog_device_model_init(void)
{
    memset(s_state, 0, sizeof(s_state));
    s_active_model = DSP_ANALOG_DEVICE_NATURAL;
    s_previous_model = DSP_ANALOG_DEVICE_NATURAL;
    s_fade_remaining = ANALOG_MODEL_SWITCH_FADE_SAMPLES;
    s_initialized = true;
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

    if (model != DSP_ANALOG_DEVICE_NATURAL &&
        model != DSP_ANALOG_DEVICE_ECC83_TRIODE &&
        model != DSP_ANALOG_DEVICE_JFET_CLASS_A) {
        model = DSP_ANALOG_DEVICE_NATURAL;
    }

    if (model != s_active_model) {
        s_previous_model = s_active_model;
        s_active_model = model;
        memset(s_state[model], 0, sizeof(s_state[model]));
        s_fade_remaining = 0U;
    }

    if (s_fade_remaining >= ANALOG_MODEL_SWITCH_FADE_SAMPLES) {
        *left = process_nonlinear_sample(model, 0U, *left);
        *right = process_nonlinear_sample(model, 1U, *right);
        return;
    }

    const float old_left = process_nonlinear_sample(
        s_previous_model, 0U, *left);
    const float old_right = process_nonlinear_sample(
        s_previous_model, 1U, *right);
    const float new_left = process_nonlinear_sample(
        s_active_model, 0U, *left);
    const float new_right = process_nonlinear_sample(
        s_active_model, 1U, *right);

    const float mix = (float)(s_fade_remaining + 1U) /
        (float)ANALOG_MODEL_SWITCH_FADE_SAMPLES;

    *left = old_left + (new_left - old_left) * mix;
    *right = old_right + (new_right - old_right) * mix;

    ++s_fade_remaining;
    if (s_fade_remaining >= ANALOG_MODEL_SWITCH_FADE_SAMPLES) {
        s_fade_remaining = ANALOG_MODEL_SWITCH_FADE_SAMPLES;
        s_previous_model = s_active_model;
    }
}
