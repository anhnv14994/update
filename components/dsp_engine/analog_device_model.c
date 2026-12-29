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

#include <esp_cpu.h>
#include <esp_heap_caps.h>
#include <math.h>
#include <stdatomic.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define ANALOG_MODEL_SWITCH_FADE_SAMPLES 441U
#define ANALOG_MODEL_PROFILE_DECIMATION 16U
#define ANALOG_MODEL_PROFILE_WINDOW_SAMPLES 276U
#define TRIODE_GRID_CURRENT_CUTOFF_V (-0.60f)
#define TRIODE_WORKER_STACK_SIZE 4096U
#define TRIODE_WORKER_PRIORITY 2U
#define TRIODE_WORKER_CORE 0

typedef struct {
    uint32_t index;
    float fraction;
} triode_lut_axis_t;

typedef struct {
    float cathode_voltage;
    float input_hp_previous_input;
    float input_hp_previous_output;
    float previous_grid_voltage;
    triode_lut_axis_t previous_grid_axis;
    float previous_stage_output;
    float output_hp_previous_output;
    float previous_grid_current;
    bool initialized;
} triode_channel_state_t;

typedef struct {
    float low_180_hz[2];
    float low_3200_hz[2];
    float band_envelope[2][3];
    float previous_band_envelope[2][3];
    float spectral_flux;
    float fast_energy;
    float slow_energy;
    float peak_hold;
    float transient_gate;
    float program_density;
    float program_drive;
    float applied_drive;
    float applied_makeup;
    uint32_t detector_decimation_counter;
    uint32_t telemetry_publish_counter;
} program_adaptive_state_t;

static triode_channel_state_t s_triode_state[2];
static program_adaptive_state_t s_program_state;

/* Keep the hot plate-current table in internal SRAM when enough heap remains.
 * A flash-mapped fallback is retained for memory-constrained boot configs. */
static const float (*s_current_lut_active)[TRIODE_GRID_POINTS] =
    s_triode_current_lut;
static bool s_current_lut_internal_sram;

/* Single-producer block handoff: DSP runs on Core 1, ECC83 runs on Core 0. */
static TaskHandle_t s_triode_worker_task;
static TaskHandle_t s_triode_worker_requester;
static float *s_triode_worker_interleaved;
static size_t s_triode_worker_frames;
static dsp_analog_device_model_t s_triode_worker_model;
static const char *TRIODE_WORKER_TAG = "triode_worker";

static dsp_analog_device_model_t s_active_model =
    DSP_ANALOG_DEVICE_NATURAL;
static dsp_analog_device_model_t s_previous_model =
    DSP_ANALOG_DEVICE_NATURAL;
static uint32_t s_fade_remaining = ANALOG_MODEL_SWITCH_FADE_SAMPLES;
static bool s_initialized;

/* Float telemetry is published as atomic IEEE-754 bit patterns. This avoids
 * locks and keeps the audio task independent from HTTP/control task timing. */
static _Atomic uint32_t s_telemetry_density_bits = 0U;
static _Atomic uint32_t s_telemetry_transient_bits = 0U;
static _Atomic uint32_t s_telemetry_drive_bits = 0x3f800000U;
static _Atomic uint32_t s_telemetry_cycles_avg = 0U;
static _Atomic uint32_t s_telemetry_cycles_max = 0U;

static uint32_t s_profile_total_cycles;
static uint32_t s_profile_max_cycles;
static uint32_t s_profile_frames;
static uint32_t s_profile_decimation;

_Static_assert(sizeof(float) == sizeof(uint32_t),
               "adaptive telemetry expects 32-bit float");

static inline uint32_t float_to_bits(float value)
{
    uint32_t bits = 0U;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static inline float bits_to_float(uint32_t bits)
{
    float value = 0.0f;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static inline void publish_program_telemetry(float density,
                                             float transient,
                                             float drive)
{
    atomic_store_explicit(&s_telemetry_density_bits,
                          float_to_bits(density), memory_order_relaxed);
    atomic_store_explicit(&s_telemetry_transient_bits,
                          float_to_bits(transient), memory_order_relaxed);
    atomic_store_explicit(&s_telemetry_drive_bits,
                          float_to_bits(drive), memory_order_relaxed);
}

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

/*
 * Fast reciprocal for positive, finite, normal audio-control denominators.
 * The bit-level seed plus two Newton steps avoids software float division.
 */
static inline float reciprocal_positive_approx(float value)
{
    if (!(value > 0.0f) || !isfinite(value))
        return 0.0f;

    union {
        float f;
        uint32_t u;
    } input = { .f = value }, estimate;

    estimate.u = 0x7EF311C3U - input.u;
    float reciprocal = estimate.f;
    reciprocal *= 2.0f - value * reciprocal;
    reciprocal *= 2.0f - value * reciprocal;
    return reciprocal;
}

/*
 * Linked-stereo Program-Adaptive Drive.
 * Slow path: programme occupancy and 3-band positive spectral flux (~0.8 s).
 * Fast path: peak-hold transient guard. Gain is only reduced, never boosted.
 * The gain returned here uses the previous detector state, preserving the
 * first edge of a kick/snare transient.
 */
static inline void program_adaptive_reset(void)
{
    memset(&s_program_state, 0, sizeof(s_program_state));
    s_program_state.program_drive = 1.0f;
    s_program_state.applied_drive = 1.0f;
    s_program_state.applied_makeup = 1.0f;
    publish_program_telemetry(0.0f, 0.0f, 1.0f);
}

static inline float program_adaptive_drive_update(float left,
                                                  float right,
                                                  float *makeup_out)
{
    program_adaptive_state_t *state = &s_program_state;
    const float applied_drive = state->applied_drive;
    const float applied_makeup = state->applied_makeup;

    if (!isfinite(left)) left = 0.0f;
    if (!isfinite(right)) right = 0.0f;

    const float channel_input[2] = {left, right};
    const float energy = 0.5f * (left * left + right * right);
    const float peak = fmaxf(fabsf(left), fabsf(right));

    /*
     * Keep the two low-pass band splitters at 44.1 kHz, but update magnitude
     * envelopes / spectral flux once per four frames (11.025 kHz). Their
     * effective coefficients are adjusted to preserve the original time
     * constants. Per-channel magnitudes are linked only after extraction, so
     * anti-phase stereo cannot cancel the detector.
     */
    for (unsigned channel = 0; channel < 2U; ++channel) {
        const float input = channel_input[channel];
        state->low_180_hz[channel] +=
            0.02531960f * (input - state->low_180_hz[channel]);
        state->low_3200_hz[channel] +=
            0.36613719f * (input - state->low_3200_hz[channel]);
    }

    state->fast_energy += 0.00018894662f *
        (energy - state->fast_energy);
    state->slow_energy += 0.00002267548f *
        (energy - state->slow_energy);
    state->peak_hold = peak > state->peak_hold
        ? peak : state->peak_hold * 0.99949622f;

    if (++state->detector_decimation_counter >= 4U) {
        state->detector_decimation_counter = 0U;
        float positive_flux = 0.0f;
        float band_energy = 0.0f;

        for (unsigned channel = 0; channel < 2U; ++channel) {
            const float input = channel_input[channel];
            const float bands[3] = {
                state->low_180_hz[channel],
                state->low_3200_hz[channel] -
                    state->low_180_hz[channel],
                input - state->low_3200_hz[channel]
            };

            for (unsigned band = 0; band < 3U; ++band) {
                const float magnitude = fabsf(bands[band]);
                const float alpha = magnitude >
                    state->band_envelope[channel][band]
                    ? 0.0090292651f : 0.0018124069f;
                state->band_envelope[channel][band] +=
                    alpha * (magnitude -
                             state->band_envelope[channel][band]);
                const float increase =
                    state->band_envelope[channel][band] -
                    state->previous_band_envelope[channel][band];
                if (increase > 0.0f) positive_flux += increase;
                state->previous_band_envelope[channel][band] =
                    state->band_envelope[channel][band];
                band_energy += state->band_envelope[channel][band];
            }
        }

        positive_flux *= 0.5f;
        band_energy *= 0.5f;
        const float flux_raw = clamp_triode(
            positive_flux * 110.25f *
                reciprocal_positive_approx(band_energy + 0.015f),
            0.0f, 1.0f);
        state->spectral_flux +=
            0.00018138946f * (flux_raw - state->spectral_flux);

        /* Slow control math runs at 11.025 kHz; audio-rate peak capture and
         * energy followers remain at 44.1 kHz. Four-frame coefficients retain
         * the original time constants for the held control targets. */
        const float crest_power_ratio =
            state->peak_hold * state->peak_hold *
            reciprocal_positive_approx(state->fast_energy + 0.0001f);
        const float transient_raw = clamp_triode(
            (crest_power_ratio - 5.0f) * 0.12f, 0.0f, 1.0f);
        const float transient_release =
            state->transient_gate * 0.9960641425f;
        state->transient_gate = transient_raw > transient_release
            ? transient_raw : transient_release;

        const float occupancy = clamp_triode(
            (state->fast_energy *
                reciprocal_positive_approx(state->slow_energy + 0.0001f) -
             0.35f) * 1.25f, 0.0f, 1.0f);
        const float density_target = clamp_triode(
            0.25f * occupancy + 0.75f * state->spectral_flux, 0.0f, 1.0f);
        state->program_density +=
            0.00011337226f * (density_target - state->program_density);

        const float drive_target = 1.0f - 0.06f * state->program_density;
        const float drive_alpha = drive_target < state->program_drive
            ? 0.00031996160f : 0.00007999760f;
        state->program_drive +=
            drive_alpha * (drive_target - state->program_drive);

        state->applied_drive = clamp_triode(
            state->program_drive * (1.0f - 0.12f * state->transient_gate),
            0.78f, 1.0f);
        state->applied_makeup =
            reciprocal_positive_approx(state->applied_drive);
    }

    /* UI telemetry only needs a 10 Hz snapshot. */
    if (++state->telemetry_publish_counter >= 4410U) {
        state->telemetry_publish_counter = 0U;
        publish_program_telemetry(
            state->program_density,
            state->transient_gate,
            applied_drive);
    }
    if (makeup_out)
        *makeup_out = applied_makeup;
    return applied_drive;
}

/* Input voltage must already be clamped to the generated LUT range. */
static inline triode_lut_axis_t triode_grid_axis(float voltage)
{
    triode_lut_axis_t axis;
    const float position =
        (voltage - TRIODE_GRID_MIN_V) * TRIODE_GRID_SCALE;

    if (position >= (float)(TRIODE_GRID_POINTS - 1U)) {
        axis.index = TRIODE_GRID_POINTS - 2U;
        axis.fraction = 1.0f;
    } else {
        axis.index = (uint32_t)position;
        axis.fraction = position - (float)axis.index;
    }
    return axis;
}

/* Input voltage must already be clamped to the generated LUT range. */
static inline triode_lut_axis_t triode_cathode_axis(float voltage)
{
    triode_lut_axis_t axis;
    const float position =
        (voltage - TRIODE_CATHODE_MIN_V) * TRIODE_CATHODE_SCALE;

    if (position >= (float)(TRIODE_CATHODE_POINTS - 1U)) {
        axis.index = TRIODE_CATHODE_POINTS - 2U;
        axis.fraction = 1.0f;
    } else {
        axis.index = (uint32_t)position;
        axis.fraction = position - (float)axis.index;
    }
    return axis;
}

static inline float triode_lookup_2d_at(
    const float table[TRIODE_CATHODE_POINTS][TRIODE_GRID_POINTS],
    triode_lut_axis_t grid,
    triode_lut_axis_t cathode)
{
    const float *row0 = table[cathode.index];
    const float *row1 = table[cathode.index + 1U];
    const float t = grid.fraction;

    const float value0 = row0[grid.index] +
        t * (row0[grid.index + 1U] - row0[grid.index]);
    const float value1 = row1[grid.index] +
        t * (row1[grid.index + 1U] - row1[grid.index]);

    return value0 + cathode.fraction * (value1 - value0);
}

/* Primitive of the piecewise-linear residual G(x)=F(x)-x/VFS,
 * evaluated from one cathode row. */
/*
 * Evaluate the current and previous plate-current values from one LUT cell.
 * When both grid coordinates share an index, the four table nodes are common
 * to both bilinear interpolations, so load them once and reuse the slopes.
 */
static inline void triode_lookup_2d_same_cell_pair(
    const float table[TRIODE_CATHODE_POINTS][TRIODE_GRID_POINTS],
    triode_lut_axis_t grid_now,
    triode_lut_axis_t grid_previous,
    triode_lut_axis_t cathode,
    float *value_now,
    float *value_previous)
{
    const float *row0 = table[cathode.index];
    const float *row1 = table[cathode.index + 1U];
    const uint32_t index = grid_now.index;

    const float cathode_left =
        row0[index] + cathode.fraction *
            (row1[index] - row0[index]);
    const float cathode_right =
        row0[index + 1U] + cathode.fraction *
            (row1[index + 1U] - row0[index + 1U]);
    const float grid_slope = cathode_right - cathode_left;

    *value_now =
        cathode_left + grid_now.fraction * grid_slope;
    *value_previous =
        cathode_left + grid_previous.fraction * grid_slope;
}

/*
 * Adjacent-cell counterpart to the same-cell pair lookup. Two neighboring
 * intervals share their middle LUT column, so six table values provide both
 * endpoint interpolations and the boundary node required by ADAA.
 */
static inline void triode_lookup_2d_adjacent_pair(
    const float table[TRIODE_CATHODE_POINTS][TRIODE_GRID_POINTS],
    triode_lut_axis_t grid_now,
    triode_lut_axis_t grid_previous,
    triode_lut_axis_t cathode,
    float *value_now,
    float *value_previous,
    float *boundary_value)
{
    const uint32_t lower_index =
        grid_now.index < grid_previous.index
            ? grid_now.index : grid_previous.index;
    const bool now_is_lower = grid_now.index == lower_index;
    const float *row0 = table[cathode.index];
    const float *row1 = table[cathode.index + 1U];

    const float cathode_left =
        row0[lower_index] + cathode.fraction *
            (row1[lower_index] - row0[lower_index]);
    const float cathode_middle =
        row0[lower_index + 1U] + cathode.fraction *
            (row1[lower_index + 1U] - row0[lower_index + 1U]);
    const float cathode_right =
        row0[lower_index + 2U] + cathode.fraction *
            (row1[lower_index + 2U] - row0[lower_index + 2U]);

    if (now_is_lower) {
        *value_now = cathode_left + grid_now.fraction *
            (cathode_middle - cathode_left);
        *value_previous = cathode_middle + grid_previous.fraction *
            (cathode_right - cathode_middle);
    } else {
        *value_now = cathode_middle + grid_now.fraction *
            (cathode_right - cathode_middle);
        *value_previous = cathode_left + grid_previous.fraction *
            (cathode_middle - cathode_left);
    }
    *boundary_value = cathode_middle;
}

static inline float triode_antiderivative_row(
    const float *current_row,
    const float *area_row,
    triode_lut_axis_t grid)
{
    const float grid_step =
        (TRIODE_GRID_MAX_V - TRIODE_GRID_MIN_V) /
        (float)(TRIODE_GRID_POINTS - 1U);
    const float grid0 =
        TRIODE_GRID_MIN_V + (float)grid.index * grid_step;
    const float grid1 = grid0 + grid_step;
    const float t = grid.fraction;
    const float t2 = t * t;

    const float f0 =
        (current_row[grid.index] - TRIODE_IQ_A) /
        (TRIODE_GM_A_PER_V * TRIODE_INPUT_VOLTS_PER_FS);
    const float f1 =
        (current_row[grid.index + 1U] - TRIODE_IQ_A) /
        (TRIODE_GM_A_PER_V * TRIODE_INPUT_VOLTS_PER_FS);
    const float g0 = f0 - grid0 / TRIODE_INPUT_VOLTS_PER_FS;
    const float g1 = f1 - grid1 / TRIODE_INPUT_VOLTS_PER_FS;

    return area_row[grid.index] + grid_step *
        (t * g0 + 0.5f * t2 * (g1 - g0));
}

/*
 * Evaluate the ADAA primitive difference with shared cathode coordinates
 * and row pointers. The old implementation recomputed the complete 2D
 * coordinate transform and row selection twice per channel/sample.
 */
static inline float triode_antiderivative_difference(
    triode_lut_axis_t grid_now,
    triode_lut_axis_t grid_previous,
    triode_lut_axis_t cathode)
{
    const float *current_row0 = s_current_lut_active[cathode.index];
    const float *current_row1 = s_current_lut_active[cathode.index + 1U];
    const float *area_row0 = s_triode_antiderivative_lut[cathode.index];
    const float *area_row1 = s_triode_antiderivative_lut[cathode.index + 1U];

    const float delta0 =
        triode_antiderivative_row(current_row0, area_row0, grid_now) -
        triode_antiderivative_row(current_row0, area_row0, grid_previous);
    const float delta1 =
        triode_antiderivative_row(current_row1, area_row1, grid_now) -
        triode_antiderivative_row(current_row1, area_row1, grid_previous);

    return delta0 + cathode.fraction * (delta1 - delta0);
}

static inline void triode_channel_reset(triode_channel_state_t *state,
                                        float current_input)
{
    memset(state, 0, sizeof(*state));
    state->cathode_voltage = TRIODE_VKQ_V;
    state->previous_grid_axis = triode_grid_axis(0.0f);
    state->input_hp_previous_input = current_input;
    state->initialized = true;
}

static inline float triode_process_sample(unsigned channel,
                                          float input,
                                          float drive_gain,
                                          float drive_makeup)
{
    triode_channel_state_t *state = &s_triode_state[channel];
    if (!isfinite(input)) input = 0.0f;
    /* The shared controller already bounds drive_gain to [0.78, 1.0]. */
    const float driven_input = input * drive_gain;
    if (!state->initialized)
        triode_channel_reset(state, driven_input);

    /* Previous-sample grid current charges Cin; with the present 0.25 V/FS
     * calibration, conduction remains an overload-only operating condition. */
    /* Ig0 is the fitted leakage/stability floor, not excess blocking charge. */
    const float excess_grid_current = fmaxf(
        state->previous_grid_current - TRIODE_GRID_CURRENT_I0_A, 0.0f);
    const float grid_charge =
        excess_grid_current *
        TRIODE_GRID_CHARGE_GAIN_V_PER_A /
        TRIODE_INPUT_VOLTS_PER_FS;
    const float input_hp =
        TRIODE_INPUT_HPF_ALPHA *
        (state->input_hp_previous_output +
         driven_input - state->input_hp_previous_input - grid_charge);
    state->input_hp_previous_input = driven_input;
    state->input_hp_previous_output = input_hp;

    /* State is initialized in-range and clamped after every prior update. */
    const float cathode_voltage = state->cathode_voltage;

    /*
     * Compute the cathode axis once and reuse it for all current and ADAA
     * lookups in this sample. This eliminates repeated 2D coordinate work.
     */
    const triode_lut_axis_t cathode_axis =
        triode_cathode_axis(cathode_voltage);
    float grid_voltage =
        TRIODE_INPUT_VOLTS_PER_FS * input_hp;
    grid_voltage = clamp_triode(
        grid_voltage, TRIODE_GRID_MIN_V, TRIODE_GRID_MAX_V);

    triode_lut_axis_t grid_axis = triode_grid_axis(grid_voltage);
    float grid_current;

    /*
     * In deep grid cut-off (Vgk <= -0.60 V), use the fitted I0 floor and skip
     * grid-current table reads. Near/inside conduction, retain the full
     * source-loading correction and LUT path.
     */
    if ((grid_voltage - cathode_voltage) <= TRIODE_GRID_CURRENT_CUTOFF_V) {
        grid_current = TRIODE_GRID_CURRENT_I0_A;
    } else {
        const float initial_grid_current = triode_lookup_2d_at(
            s_triode_grid_current_lut, grid_axis, cathode_axis);
        grid_voltage = clamp_triode(
            grid_voltage -
                TRIODE_SOURCE_IMPEDANCE_OHM * initial_grid_current,
            TRIODE_GRID_MIN_V, TRIODE_GRID_MAX_V);
        grid_axis = triode_grid_axis(grid_voltage);
        grid_current = triode_lookup_2d_at(
            s_triode_grid_current_lut, grid_axis, cathode_axis);
    }

    const float delta_grid =
        grid_voltage - state->previous_grid_voltage;
    const bool grid_delta_active =
        fabsf(delta_grid) >= TRIODE_ADAA_EPSILON_V;
    const triode_lut_axis_t previous_grid_axis =
        state->previous_grid_axis;
    uint32_t index_distance = UINT32_MAX;
    float plate_current;
    float previous_plate_current = 0.0f;
    float boundary_plate_current = 0.0f;

    if (grid_delta_active) {
        index_distance =
            grid_axis.index > previous_grid_axis.index
                ? grid_axis.index - previous_grid_axis.index
                : previous_grid_axis.index - grid_axis.index;
    }

    if (grid_delta_active && index_distance == 0U) {
        triode_lookup_2d_same_cell_pair(
            s_current_lut_active, grid_axis, previous_grid_axis,
            cathode_axis, &plate_current, &previous_plate_current);
    } else if (grid_delta_active && index_distance == 1U) {
        triode_lookup_2d_adjacent_pair(
            s_current_lut_active, grid_axis, previous_grid_axis,
            cathode_axis, &plate_current, &previous_plate_current,
            &boundary_plate_current);
    } else {
        plate_current = triode_lookup_2d_at(
            s_current_lut_active, grid_axis, cathode_axis);
    }
    state->previous_grid_current = grid_current;

    const float instantaneous_transfer =
        (plate_current - TRIODE_IQ_A) /
        (TRIODE_GM_A_PER_V * TRIODE_INPUT_VOLTS_PER_FS);
    const float linear_input =
        grid_voltage / TRIODE_INPUT_VOLTS_PER_FS;
    const float residual_now = instantaneous_transfer - linear_input;

    /*
     * Exact ADAA fast path for the piecewise-linear LUT:
     * - Same grid cell: the residual is linear, so its interval average is
     *   exactly the mean of the two endpoint residuals.
     * - Adjacent grid cells: integrate the two linear pieces around their
     *   shared node with two trapezoids.
     *
     * Both cases evaluate the previous endpoint at the current cathode axis,
     * matching the quasi-static cathode freeze used by the full primitive.
     * Larger jumps retain the original antiderivative implementation.
     */
    float stage_output;
    if (!grid_delta_active) {
        stage_output = instantaneous_transfer;
    } else {
        if (index_distance <= 1U) {
            const float previous_transfer =
                (previous_plate_current - TRIODE_IQ_A) /
                (TRIODE_GM_A_PER_V * TRIODE_INPUT_VOLTS_PER_FS);
            const float previous_linear =
                state->previous_grid_voltage /
                TRIODE_INPUT_VOLTS_PER_FS;
            const float residual_previous =
                previous_transfer - previous_linear;

            float residual_average;
            if (index_distance == 0U) {
                residual_average =
                    0.5f * (residual_previous + residual_now);
            } else {
                const uint32_t boundary_index =
                    (grid_axis.index < previous_grid_axis.index
                        ? grid_axis.index
                        : previous_grid_axis.index) + 1U;
                const float boundary_plate_at_edge =
                    boundary_plate_current;
                const float boundary_voltage =
                    TRIODE_GRID_MIN_V +
                    (float)boundary_index *
                        (1.0f / TRIODE_GRID_SCALE);
                const float boundary_transfer =
                    (boundary_plate_at_edge - TRIODE_IQ_A) /
                    (TRIODE_GM_A_PER_V *
                     TRIODE_INPUT_VOLTS_PER_FS);
                const float boundary_residual =
                    boundary_transfer -
                    boundary_voltage / TRIODE_INPUT_VOLTS_PER_FS;

                const bool rising = delta_grid > 0.0f;
                const float low_voltage = rising
                    ? state->previous_grid_voltage : grid_voltage;
                const float high_voltage = rising
                    ? grid_voltage : state->previous_grid_voltage;
                const float low_residual = rising
                    ? residual_previous : residual_now;
                const float high_residual = rising
                    ? residual_now : residual_previous;
                const float lower_area =
                    0.5f * (low_residual + boundary_residual) *
                    (boundary_voltage - low_voltage);
                const float upper_area =
                    0.5f * (boundary_residual + high_residual) *
                    (high_voltage - boundary_voltage);
                residual_average =
                    (lower_area + upper_area) *
                    reciprocal_positive_approx(fabsf(delta_grid));
            }

            stage_output = linear_input + residual_average;
        } else {
            const float residual_area_delta =
                triode_antiderivative_difference(
                    grid_axis, previous_grid_axis, cathode_axis);
            const float inverse_delta = reciprocal_positive_approx(
                fabsf(delta_grid)) * (delta_grid < 0.0f ? -1.0f : 1.0f);
            stage_output = linear_input +
                residual_area_delta * inverse_delta;
        }
    }
    state->previous_grid_voltage = grid_voltage;
    state->previous_grid_axis = grid_axis;

    /* Cathode current is Ik = Ia + Ig, not plate current alone. */
    state->cathode_voltage =
        TRIODE_CATHODE_LPF_ALPHA * cathode_voltage +
        (1.0f - TRIODE_CATHODE_LPF_ALPHA) *
            (TRIODE_CATHODE_RESISTOR_OHM *
             (plate_current + grid_current));
    state->cathode_voltage = clamp_triode(
        state->cathode_voltage,
        TRIODE_CATHODE_MIN_V, TRIODE_CATHODE_MAX_V);

    /* Preserve unity small-signal level while changing nonlinear drive. */
    stage_output *= drive_makeup;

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
                                           float input,
                                           float drive_gain,
                                           float drive_makeup)
{
    if (model == DSP_ANALOG_DEVICE_ECC83_TRIODE)
        return triode_process_sample(
            channel, input, drive_gain, drive_makeup);
    return input;
}

void analog_device_model_reset(void)
{
    memset(s_triode_state, 0, sizeof(s_triode_state));
    program_adaptive_reset();
    s_previous_model = s_active_model;
    s_fade_remaining = ANALOG_MODEL_SWITCH_FADE_SAMPLES;
}


static void triode_worker_task(void *arg)
{
    (void)arg;
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        TaskHandle_t requester = s_triode_worker_requester;
        float *interleaved = s_triode_worker_interleaved;
        const size_t frames = s_triode_worker_frames;
        const dsp_analog_device_model_t model = s_triode_worker_model;
        if (interleaved) {
            for (size_t frame = 0; frame < frames; ++frame) {
                analog_device_model_process_frame(
                    model,
                    &interleaved[frame * 2U],
                    &interleaved[frame * 2U + 1U]);
            }
        }
        s_triode_worker_interleaved = NULL;
        s_triode_worker_frames = 0U;
        s_triode_worker_requester = NULL;
        if (requester)
            xTaskNotifyGive(requester);
    }
}

void analog_device_model_init(void)
{
    /* The 65 x 129 float plate-current LUT is the busiest random-access table.
     * Copy it to internal SRAM only when a conservative heap reserve remains;
     * otherwise keep using the original read-only flash-mapped table. */
    if (!s_current_lut_internal_sram) {
        const size_t lut_bytes = sizeof(s_triode_current_lut);
        const uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
        const size_t free_bytes = heap_caps_get_free_size(caps);
        const size_t largest_block = heap_caps_get_largest_free_block(caps);
        const size_t reserve_bytes = 128U * 1024U;

        if (free_bytes >= lut_bytes + reserve_bytes &&
            largest_block >= lut_bytes) {
            float (*lut_copy)[TRIODE_GRID_POINTS] =
                heap_caps_malloc(lut_bytes, caps);
            if (lut_copy) {
                memcpy(lut_copy, s_triode_current_lut, lut_bytes);
                s_current_lut_active =
                    (const float (*)[TRIODE_GRID_POINTS])lut_copy;
                s_current_lut_internal_sram = true;
            }
        }
    }

    memset(s_triode_state, 0, sizeof(s_triode_state));
    program_adaptive_reset();
    s_active_model = DSP_ANALOG_DEVICE_NATURAL;
    s_previous_model = DSP_ANALOG_DEVICE_NATURAL;
    s_fade_remaining = ANALOG_MODEL_SWITCH_FADE_SAMPLES;

    if (!s_triode_worker_task) {
        BaseType_t worker_result = xTaskCreatePinnedToCore(
            triode_worker_task, "triode_core0", TRIODE_WORKER_STACK_SIZE,
            NULL, TRIODE_WORKER_PRIORITY, &s_triode_worker_task,
            TRIODE_WORKER_CORE);
        if (worker_result == pdPASS) {
            ESP_LOGI(TRIODE_WORKER_TAG,
                     "ECC83 block worker started on Core %d (priority %u)",
                     TRIODE_WORKER_CORE, TRIODE_WORKER_PRIORITY);
        } else {
            s_triode_worker_task = NULL;
            ESP_LOGW(TRIODE_WORKER_TAG,
                     "Core 0 worker unavailable; Triode will run inline on the DSP task");
        }
    }
    s_initialized = true;
}

void analog_device_model_get_telemetry(
    analog_device_model_telemetry_t *telemetry)
{
    if (!telemetry)
        return;

    telemetry->program_density = bits_to_float(atomic_load_explicit(
        &s_telemetry_density_bits, memory_order_relaxed));
    telemetry->transient_guard = bits_to_float(atomic_load_explicit(
        &s_telemetry_transient_bits, memory_order_relaxed));
    telemetry->drive_gain = bits_to_float(atomic_load_explicit(
        &s_telemetry_drive_bits, memory_order_relaxed));
    telemetry->current_lut_internal_sram = s_current_lut_internal_sram;
    telemetry->cycles_avg_per_frame = atomic_load_explicit(
        &s_telemetry_cycles_avg, memory_order_relaxed);
    telemetry->cycles_max_per_frame = atomic_load_explicit(
        &s_telemetry_cycles_max, memory_order_relaxed);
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

    const bool profile_this_frame =
        (++s_profile_decimation >= ANALOG_MODEL_PROFILE_DECIMATION);
    if (profile_this_frame)
        s_profile_decimation = 0U;
    const uint32_t profile_start_cycles = profile_this_frame
        ? esp_cpu_get_cycle_count() : 0U;

    if (model != DSP_ANALOG_DEVICE_NATURAL &&
        model != DSP_ANALOG_DEVICE_ECC83_TRIODE) {
        model = DSP_ANALOG_DEVICE_NATURAL;
    }

    if (model != s_active_model) {
        s_previous_model = s_active_model;
        s_active_model = model;
        memset(s_triode_state, 0, sizeof(s_triode_state));
        program_adaptive_reset();
        s_fade_remaining = 0U;
    }

    float drive_makeup = 1.0f;
    const float drive_gain = model == DSP_ANALOG_DEVICE_ECC83_TRIODE
        ? program_adaptive_drive_update(*left, *right, &drive_makeup)
        : 1.0f;

    if (s_fade_remaining >= ANALOG_MODEL_SWITCH_FADE_SAMPLES) {
        *left = process_device_sample(
            model, 0U, *left, drive_gain, drive_makeup);
        *right = process_device_sample(
            model, 1U, *right, drive_gain, drive_makeup);
    } else {
        const float old_left = process_device_sample(
            s_previous_model, 0U, *left, drive_gain, drive_makeup);
        const float old_right = process_device_sample(
            s_previous_model, 1U, *right, drive_gain, drive_makeup);
        const float new_left = process_device_sample(
            s_active_model, 0U, *left, drive_gain, drive_makeup);
        const float new_right = process_device_sample(
            s_active_model, 1U, *right, drive_gain, drive_makeup);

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
    if (profile_this_frame) {
        const uint32_t elapsed_cycles =
            esp_cpu_get_cycle_count() - profile_start_cycles;
        s_profile_total_cycles += elapsed_cycles;
        if (elapsed_cycles > s_profile_max_cycles)
            s_profile_max_cycles = elapsed_cycles;

        if (++s_profile_frames >= ANALOG_MODEL_PROFILE_WINDOW_SAMPLES) {
            const uint32_t average_cycles =
                s_profile_total_cycles / ANALOG_MODEL_PROFILE_WINDOW_SAMPLES;
            atomic_store_explicit(&s_telemetry_cycles_avg,
                                  average_cycles, memory_order_relaxed);
            atomic_store_explicit(&s_telemetry_cycles_max,
                                  s_profile_max_cycles, memory_order_relaxed);
            s_profile_total_cycles = 0U;
            s_profile_max_cycles = 0U;
            s_profile_frames = 0U;
        }
    }
}


void analog_device_model_process_block_on_core0(
    dsp_analog_device_model_t model,
    float *interleaved_lr,
    size_t frames)
{
    if (!interleaved_lr || frames == 0U)
        return;

    if (model != DSP_ANALOG_DEVICE_ECC83_TRIODE || !s_triode_worker_task) {
        for (size_t frame = 0; frame < frames; ++frame) {
            analog_device_model_process_frame(
                model,
                &interleaved_lr[frame * 2U],
                &interleaved_lr[frame * 2U + 1U]);
        }
        return;
    }

    /* Only audio_dsp_task submits work; notification transfers buffer ownership. */
    s_triode_worker_requester = xTaskGetCurrentTaskHandle();
    s_triode_worker_interleaved = interleaved_lr;
    s_triode_worker_frames = frames;
    s_triode_worker_model = model;
    xTaskNotifyGive(s_triode_worker_task);
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}
