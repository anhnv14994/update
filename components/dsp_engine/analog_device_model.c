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

/* Interpolate the piecewise-linear transfer F(x). */
static inline float lut_lookup_transfer(
    const float *transfer,
    float input)
{
    if (input <= ANALOG_MODEL_LUT_MIN)
        return transfer[0];
    if (input >= ANALOG_MODEL_LUT_MAX)
        return transfer[ANALOG_MODEL_LUT_POINTS - 1U];

    const float position =
        (input - ANALOG_MODEL_LUT_MIN) * ANALOG_MODEL_LUT_SCALE;
    const uint32_t index = (uint32_t)position;
    const float fraction = position - (float)index;

    return transfer[index] +
        fraction * (transfer[index + 1U] - transfer[index]);
}

/*
 * Evaluate A(x)=integral(F(x)-x) consistently with the piecewise-linear
 * nonlinear residual G(x)=F(x)-x. Each interval's primitive is quadratic:
 * A(x) = A[i] + dx * (t*G[i] + 0.5*t^2*(G[i+1]-G[i])).
 * This makes residual-only ADAA exact for the represented LUT curve while
 * the unity linear path remains the current input sample.
 */
static inline float lut_lookup_antiderivative(
    const float *transfer,
    const float *antiderivative,
    float input)
{
    if (input <= ANALOG_MODEL_LUT_MIN)
        return antiderivative[0];
    if (input >= ANALOG_MODEL_LUT_MAX)
        return antiderivative[ANALOG_MODEL_LUT_POINTS - 1U];

    const float position =
        (input - ANALOG_MODEL_LUT_MIN) * ANALOG_MODEL_LUT_SCALE;
    const uint32_t index = (uint32_t)position;
    const float fraction = position - (float)index;
    const float interval = 1.0f / ANALOG_MODEL_LUT_SCALE;
    const float x0 = ANALOG_MODEL_LUT_MIN + (float)index * interval;
    const float x1 = x0 + interval;
    const float g0 = transfer[index] - x0;
    const float g1 = transfer[index + 1U] - x1;

    return antiderivative[index] + interval *
        (fraction * g0 +
         0.5f * fraction * fraction * (g1 - g0));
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

    /* Bound the model input to the generated, physically solved load line. */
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
        return lut_lookup_transfer(transfer, input);
    }

    const float previous = state->previous_input;
    const float delta = input - previous;
    const float midpoint = 0.5f * (input + previous);
    float output;

    if (fabsf(delta) < ANALOG_MODEL_ADAA_EPSILON) {
        output = input +
            (lut_lookup_transfer(transfer, midpoint) - midpoint);
    } else {
        const float area_now = lut_lookup_antiderivative(
            transfer, antiderivative, input);
        const float area_previous = lut_lookup_antiderivative(
            transfer, antiderivative, previous);
        const float nonlinear_residual =
            (area_now - area_previous) / delta;
        output = input + nonlinear_residual;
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
