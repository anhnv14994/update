/*
 * V9.1 ECC83 dynamic reference stage.
 *
 * Reference circuit:
 *   B+ 350 V, Ra 220 kOhm, Rk 1.5 kOhm || 50 uF,
 *   grid leak 1 MOhm, input/output coupling 10 nF,
 *   following-stage load 680 kOhm.
 *
 * Offline Koren/load-line solving creates a 2D current LUT indexed by
 * instantaneous grid voltage and cathode-capacitor state. Runtime models
 * input/output coupling and cathode memory with explicit one-pole RC states.
 *
 * The nonlinear core is evaluated at 2x using linear input interpolation.
 * No per-sample circuit iteration, allocation, lock, NVS, logging, pow/exp/
 * sqrt or RMS-envelope imitation is performed in the audio task.
 */

#include "analog_device_model.h"
#include "analog_device_model_tables.h"

#include <math.h>
#include <string.h>

#define ANALOG_MODEL_SWITCH_FADE_SAMPLES 441U
#define TRIODE_OVERSAMPLE 2U
#define TRIODE_CATHODE_RESISTOR_OHM 1500.0f

typedef struct {
    float cathode_voltage;
    float previous_input;
    float input_hp_previous_input;
    float input_hp_previous_output;
    float previous_stage_output;
    float output_hp_previous_output;
    bool initialized;
} triode_channel_state_t;

static triode_channel_state_t s_triode_state[2];

static dsp_analog_device_model_t s_active_model =
    DSP_ANALOG_DEVICE_NATURAL;
static dsp_analog_device_model_t s_previous_model =
    DSP_ANALOG_DEVICE_NATURAL;
static uint32_t s_fade_remaining = ANALOG_MODEL_SWITCH_FADE_SAMPLES;
static bool s_initialized;

static inline float clamp_triode(float value, float low, float high)
{
    if (!(value == value))
        return 0.0f;
    if (value < low)
        return low;
    if (value > high)
        return high;
    return value;
}

static inline float triode_current_lookup(float grid_voltage,
                                          float cathode_voltage)
{
    grid_voltage = clamp_triode(
        grid_voltage, TRIODE_GRID_MIN_V, TRIODE_GRID_MAX_V);
    cathode_voltage = clamp_triode(
        cathode_voltage, TRIODE_CATHODE_MIN_V, TRIODE_CATHODE_MAX_V);

    const float grid_position =
        (grid_voltage - TRIODE_GRID_MIN_V) * TRIODE_GRID_SCALE;
    const float cathode_position =
        (cathode_voltage - TRIODE_CATHODE_MIN_V) *
        TRIODE_CATHODE_SCALE;

    uint32_t grid_index;
    float grid_fraction;
    if (grid_position >= (float)(TRIODE_GRID_POINTS - 1U)) {
        grid_index = TRIODE_GRID_POINTS - 2U;
        grid_fraction = 1.0f;
    } else {
        grid_index = (uint32_t)grid_position;
        grid_fraction = grid_position - (float)grid_index;
    }

    uint32_t cathode_index;
    float cathode_fraction;
    if (cathode_position >= (float)(TRIODE_CATHODE_POINTS - 1U)) {
        cathode_index = TRIODE_CATHODE_POINTS - 2U;
        cathode_fraction = 1.0f;
    } else {
        cathode_index = (uint32_t)cathode_position;
        cathode_fraction = cathode_position - (float)cathode_index;
    }

    const float *row0 = s_triode_current_lut[cathode_index];
    const float *row1 = s_triode_current_lut[cathode_index + 1U];

    const float current_row0 =
        row0[grid_index] +
        grid_fraction * (row0[grid_index + 1U] - row0[grid_index]);
    const float current_row1 =
        row1[grid_index] +
        grid_fraction * (row1[grid_index + 1U] - row1[grid_index]);

    return current_row0 +
        cathode_fraction * (current_row1 - current_row0);
}

static inline void triode_channel_reset(triode_channel_state_t *state,
                                        float current_input)
{
    memset(state, 0, sizeof(*state));
    state->cathode_voltage = TRIODE_VKQ_V;
    state->previous_input = current_input;
    state->input_hp_previous_input = current_input;
    state->initialized = true;
}

static inline float triode_process_sample(unsigned channel, float input)
{
    triode_channel_state_t *state = &s_triode_state[channel];

    if (!isfinite(input))
        input = 0.0f;

    if (!state->initialized)
        triode_channel_reset(state, input);

    const float midpoint_input =
        0.5f * (state->previous_input + input);
    float stage_output = 0.0f;

    for (unsigned sub = 0; sub < TRIODE_OVERSAMPLE; ++sub) {
        const float source_sample =
            (sub == 0U) ? midpoint_input : input;

        /* Philips 10 nF input coupling capacitor + 1 MOhm grid leak. */
        const float input_hp =
            TRIODE_INPUT_HPF_ALPHA_2X *
            (state->input_hp_previous_output +
             source_sample - state->input_hp_previous_input);
        state->input_hp_previous_input = source_sample;
        state->input_hp_previous_output = input_hp;

        const float grid_voltage =
            TRIODE_INPUT_VOLTS_PER_FS * input_hp;

        const float cathode_voltage = clamp_triode(
            state->cathode_voltage,
            TRIODE_CATHODE_MIN_V, TRIODE_CATHODE_MAX_V);

        const float plate_current =
            triode_current_lookup(grid_voltage, cathode_voltage);

        /*
         * Common-cathode inversion is polarity-corrected for the DSP chain.
         * Normalize the high-frequency small-signal slope to unity.
         */
        stage_output =
            (plate_current - TRIODE_IQ_A) /
            (TRIODE_GM_A_PER_V * TRIODE_INPUT_VOLTS_PER_FS);

        /* Cathode current charges/discharges the 50 uF bypass capacitor. */
        state->cathode_voltage =
            TRIODE_CATHODE_LPF_ALPHA_2X * cathode_voltage +
            (1.0f - TRIODE_CATHODE_LPF_ALPHA_2X) *
                (TRIODE_CATHODE_RESISTOR_OHM * plate_current);
        state->cathode_voltage = clamp_triode(
            state->cathode_voltage,
            TRIODE_CATHODE_MIN_V, TRIODE_CATHODE_MAX_V);

        /* 10 nF output coupling capacitor driving the 680 kOhm next stage. */
        const float output_hp =
            TRIODE_OUTPUT_HPF_ALPHA_2X *
            (state->output_hp_previous_output +
             stage_output - state->previous_stage_output);
        state->previous_stage_output = stage_output;
        state->output_hp_previous_output = output_hp;
    }

    state->previous_input = input;
    return state->output_hp_previous_output;
}

static inline float process_device_sample(dsp_analog_device_model_t model,
                                           unsigned channel,
                                           float input)
{
    if (model == DSP_ANALOG_DEVICE_ECC83_TRIODE)
        return triode_process_sample(channel, input);
    return input;
}

void analog_device_model_reset(void)
{
    memset(s_triode_state, 0, sizeof(s_triode_state));
    s_previous_model = s_active_model;
    s_fade_remaining = ANALOG_MODEL_SWITCH_FADE_SAMPLES;
}

void analog_device_model_init(void)
{
    memset(s_triode_state, 0, sizeof(s_triode_state));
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
        model != DSP_ANALOG_DEVICE_ECC83_TRIODE) {
        model = DSP_ANALOG_DEVICE_NATURAL;
    }

    if (model != s_active_model) {
        s_previous_model = s_active_model;
        s_active_model = model;
        if (model == DSP_ANALOG_DEVICE_ECC83_TRIODE)
            memset(s_triode_state, 0, sizeof(s_triode_state));
        s_fade_remaining = 0U;
    }

    if (s_fade_remaining >= ANALOG_MODEL_SWITCH_FADE_SAMPLES) {
        *left = process_device_sample(model, 0U, *left);
        *right = process_device_sample(model, 1U, *right);
        return;
    }

    const float old_left =
        process_device_sample(s_previous_model, 0U, *left);
    const float old_right =
        process_device_sample(s_previous_model, 1U, *right);
    const float new_left =
        process_device_sample(s_active_model, 0U, *left);
    const float new_right =
        process_device_sample(s_active_model, 1U, *right);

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
