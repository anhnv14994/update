#ifndef I2S_OUTPUT_H
#define I2S_OUTPUT_H

#include <stdint.h>
#include <stddef.h>

/**
 * @brief Initialize I2S output with the given pin assignments.
 *        Pin values should come from config_manager_load().
 *
 * @param bck_pin  Bit clock pin
 * @param ws_pin   Word select (LCK) pin
 * @param dout_pin Data out pin
 */
void i2s_output_init(int bck_pin, int ws_pin, int dout_pin);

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
void i2s_output_request_fade_in(void);\n\n// PCM5102A hardware soft mute via XSMT (LOW=mute, HIGH=unmute).\nvoid i2s_output_soft_mute(void);\nvoid i2s_output_soft_unmute(void);

#endif // I2S_OUTPUT_H