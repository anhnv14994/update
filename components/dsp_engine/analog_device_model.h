#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "dsp_engine.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Audio-task-owned, allocation-free analog circuit behavioral models. */
void analog_device_model_init(void);
void analog_device_model_reset(void);
void analog_device_model_process_frame(
    dsp_analog_device_model_t model,
    float *left,
    float *right);

#ifdef __cplusplus
}
#endif
