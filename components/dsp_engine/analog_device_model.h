#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "dsp_engine.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Audio-task-owned, allocation-free analog circuit behavioral models. */
typedef struct {
    float program_density;
    float transient_guard;
    float drive_gain;
    bool current_lut_internal_sram;
    uint32_t cycles_avg_per_frame;
    uint32_t cycles_max_per_frame;
} analog_device_model_telemetry_t;

/* Lock-free read-only snapshot for the control/API task. */
void analog_device_model_get_telemetry(
    analog_device_model_telemetry_t *telemetry);
void analog_device_model_init(void);
void analog_device_model_reset(void);
void analog_device_model_process_frame(
    dsp_analog_device_model_t model,
    float *left,
    float *right);

/* Interleaved stereo block handoff to the dedicated low-priority Core 0 worker. */
void analog_device_model_process_block_on_core0(
    dsp_analog_device_model_t model,
    float *interleaved_lr,
    size_t frames);

#ifdef __cplusplus
}
#endif
