#ifndef I2S_OUTPUT_H
#define I2S_OUTPUT_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "abl_lite.h"

/**
 * @brief Initialize I2S output with the given pin assignments.
 *        Pin values should come from config_manager_load().
 *
 * @param bck_pin  Bit clock pin
 * @param ws_pin   Word select (LCK) pin
 * @param dout_pin Data out pin
 */
void i2s_output_init(int bck_pin, int ws_pin, int dout_pin);

/* PCM5102A XSMT hardware soft-mute (GPIO12, active-low).
 * mute=true asserts mute immediately; mute=false queues unmute after first successful I2S write.
 */
void i2s_output_soft_mute_init(void);
void i2s_output_soft_mute(bool mute);

// Write interleaved normalized float32 audio; final volume/fade and 24-bit quantization happen here.
void i2s_output_write_f32(const float *samples, size_t frames);

// Compatibility wrapper for interleaved stereo PCM16 input.
void i2s_output_write(const uint8_t *data, size_t len);

// Stop and release I2S channel
void i2s_output_deinit(void);

// Set software volume (0.0 to 1.0)
void i2s_output_set_volume(float volume);

/* Smooth final-output transitions for DSP/preset updates and new streams. */
void i2s_output_transition_begin(void);
void i2s_output_transition_end(void);
void i2s_output_request_fade_in(void);

/* Optional bass-band look-ahead limiter (only active when CONFIG_ABL_LITE_ENABLE=y). */
void i2s_output_abl_configure(const abl_lite_config_t *cfg);
void i2s_output_abl_get_stats(float *bass_gr_db, float *rms_gr_db);

#endif // I2S_OUTPUT_H