/*
 * V9.1 ECC83 dynamic reference stage.
 *
 * Reference circuit:
 *   B+ 350 V, Ra 220 kOhm, Rk 1.5 kOhm || 50 uF,
 *   grid leak 1 MOhm, input/output coupling 10 nF,
 *   following-stage load 680 kOhm.
 *
 * Offline Koren/load-line solving creates 2D current and residual-
 * antiderivative tables indexed by grid voltage and cathode state. Runtime
 * models input/output coupling and cathode memory with explicit one-pole RC
 * states. First-order ADAA is applied to the nonlinear residual at the
 * current cathode state (quasi-static state freeze over one sample).
 *
 * No per-sample circuit iteration, allocation, lock, NVS, logging, pow/exp/
 * sqrt or RMS-envelope imitation is performed in the audio task.
 */

#include "analog_device_model.h"
#include "analog_device_model_tables.h"

#include <math.h>
#include <string.h>

#define ANALOG_MODEL_SWITCH_FADE_SAMPLES 441U

typedef struct {
    float cathode_voltage;
    float input_hp_previous_input;
    float input_hp_previous_output;
    float previous_grid_voltage;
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

static inline float triode_lookup_2d(
    const float table[TRIODE_CATHODE_POINTS][TRIODE_GRID_POINTS],
    float grid_voltage,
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

    const float *row0 = table[cathode_index];
    const float *row1 = table[cathode_index + 1U];

    const float value_row0 =
        row0[grid_index] +
        grid_fraction * (row0[grid_index + 1U] - row0[grid_index]);
    const float value_row1 =
        row1[grid_index] +
        grid_fraction * (row1[grid_index + 1U] - row1[grid_index]);

    return value_row0 +
        cathode_fraction * (value_row1 - value_row0);
}

static inline float triode_antiderivative_lookup(float grid_voltage,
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

    const float *current_row0 = s_triode_current_lut[cathode_index];
    const float *current_row1 = s_triode_current_lut[cathode_index + 1U];
    const float *area_row0 = s_triode_antiderivative_lut[cathode_index];
    const float *area_row1 = s_triode_antiderivative_lut[cathode_index + 1U];

    const float grid_step =
        (TRIODE_GRID_MAX_V - TRIODE_GRID_MIN_V) /
        (float)(TRIODE_GRID_POINTS - 1U);
    const float grid0 =
        TRIODE_GRID_MIN_V + (float)grid_index * grid_step;
    const float grid1 = grid0 + grid_step;
    const float t = grid_fraction;
    const float t2 = t * t;

    const float f00 =
        (current_row0[grid_index] - TRIODE_IQ_A) /
        (TRIODE_GM_A_PER_V * TRIODE_INPUT_VOLTS_PER_FS);
    const float f01 =
        (current_row0[grid_index + 1U] - TRIODE_IQ_A) /
        (TRIODE_GM_A_PER_V * TRIODE_INPUT_VOLTS_PER_FS);
    const float f10 =
        (current_row1[grid_index] - TRIODE_IQ_A) /
        (TRIODE_GM_A_PER_V * TRIODE_INPUT_VOLTS_PER_FS);
    const float f11 =
        (current_row1[grid_index + 1U] - TRIODE_IQ_A) /
        (TRIODE_GM_A_PER_V * TRIODE_INPUT_VOLTS_PER_FS);

    const float g00 = f00 - grid0 / TRIODE_INPUT_VOLTS_PER_FS;
    const float g01 = f01 - grid1 / TRIODE_INPUT_VOLTS_PER_FS;
    const float g10 = f10 - grid0 / TRIODE_INPUT_VOLTS_PER_FS;
    const float g11 = f11 - grid1 / TRIODE_INPUT_VOLTS_PER_FS;

    /* Quadratic primitive of the linearly interpolated residual G=F-x. */
    const float area0 = area_row0[grid_index] + grid_step *
        (t * g00 + 0.5f * t2 * (g01 - g00));
    const float area1 = area_row1[grid_index] + grid_step *
        (t * g10 + 0.5f * t2 * (g11 - g10));

    return area0 + cathode_fraction * (area1 - area0);
}

static inline void triode_channel_reset(triode_channel_state_t *state,
                                        float current_input)
{
    memset(state, 0, sizeof(*state));
    state->cathode_voltage = TRIODE_VKQ_V;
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

    /* Philips 10 nF input coupling capacitor + 1 MOhm grid leak. */
    const float input_hp =
        TRIODE_INPUT_HPF_ALPHA *
        (state->input_hp_previous_output +
         input - state->input_hp_previous_input);
    state->input_hp_previous_input = input;
    state->input_hp_previous_output = input_hp;

    float grid_voltage =
        TRIODE_INPUT_VOLTS_PER_FS * input_hp;
    grid_voltage = clamp_triode(
        grid_voltage, TRIODE_GRID_MIN_V, TRIODE_GRID_MAX_V);

    const float cathode_voltage = clamp_triode(
        state->cathode_voltage,
        TRIODE_CATHODE_MIN_V, TRIODE_CATHODE_MAX_V);

    const float plate_current = triode_lookup_2d(
        s_triode_current_lut, grid_voltage, cathode_voltage);
    const float instantaneous_transfer =
        (plate_current - TRIODE_IQ_A) /
        (TRIODE_GM_A_PER_V * TRIODE_INPUT_VOLTS_PER_FS);

    /*
     * Quasi-static first-order ADAA:
     * freeze the slow cathode state over this input interval and integrate
     * only G(vg,Vk)=F(vg,Vk)-vg/VFS. The unity linear path remains direct.
     */
    const float delta_grid =
        grid_voltage - state->previous_grid_voltage;
    float stage_output;

    if (fabsf(delta_grid) < TRIODE_ADAA_EPSILON_V) {
        stage_output = instantaneous_transfer;
    } else {
        const float area_now = triode_antiderivative_lookup(
            grid_voltage, cathode_voltage);
        const float area_previous = triode_antiderivative_lookup(
            state->previous_grid_voltage, cathode_voltage);
        const float nonlinear_residual =
            (area_now - area_previous) / delta_grid;
        stage_output = input_hp + nonlinear_residual;
    }
    state->previous_grid_voltage = grid_voltage;

    /* Cathode current charges/discharges the 50 uF bypass capacitor. */
    state->cathode_voltage =
        TRIODE_CATHODE_LPF_ALPHA * cathode_voltage +
        (1.0f - TRIODE_CATHODE_LPF_ALPHA) *
            (TRIODE_CATHODE_RESISTOR_OHM * plate_current);
    state->cathode_voltage = clamp_triode(
        state->cathode_voltage,
        TRIODE_CATHODE_MIN_V, TRIODE_CATHODE_MAX_V);

    /* 10 nF output coupling capacitor driving the 680 kOhm next stage. */
    const float output_hp =
        TRIODE_OUTPUT_HPF_ALPHA *
        (state->output_hp_previous_output +
         stage_output - state->previous_stage_output);
    state->previous_stage_output = stage_output;
    state->output_hp_previous_output = output_hp;

    return output_hp;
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
