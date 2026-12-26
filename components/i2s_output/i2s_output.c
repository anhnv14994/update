#include "i2s_output.h"

#include <math.h>
#include <stdatomic.h>
#include <stdint.h>

#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "abl_lite.h"

static const char *TAG = "i2s_output";

static bool i2s_output_pin_allowed(int pin)
{
    switch (pin) {
        case 1: case 2:
        case 4: case 5: case 6: case 7: case 8:
        case 9: case 10: case 11:
        case 13: case 14: case 15: case 16: case 17: case 18:
            return true;
        default:
            return false;
    }
}

static bool i2s_output_pin_map_valid(int bck_pin, int ws_pin, int dout_pin)
{
    return i2s_output_pin_allowed(bck_pin) &&
           i2s_output_pin_allowed(ws_pin) &&
           i2s_output_pin_allowed(dout_pin) &&
           bck_pin != ws_pin &&
           bck_pin != dout_pin &&
           ws_pin != dout_pin;
}

#define I2S_VOLUME_BUFFER_SAMPLES 1024U /* 512 stereo frames / 4096 bytes */
#define I2S_VOLUME_RAMP_ALPHA       0.002830453811f /* 8 ms at 44.1 kHz, once per frame */
#define I2S_TRANSITION_RAMP_SAMPLES 441U /* 10 ms at 44.1 kHz */
#define PCM5102A_XSMT_GPIO GPIO_NUM_12

/* Keep the DAC muted until the first complete I2S block of a new stream. */
static _Atomic bool xsmt_unmute_after_write = false;

void i2s_output_soft_mute_init(void)
{
    /* Preload LOW before switching the pin to output; external 11k pulldown
     * also holds XSMT LOW throughout reset/boot while GPIO12 is high-Z.
     */
    (void)gpio_set_level(PCM5102A_XSMT_GPIO, 0);
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << PCM5102A_XSMT_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    const esp_err_t err = gpio_config(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PCM5102A XSMT GPIO12 init failed: %s", esp_err_to_name(err));
        return;
    }
    (void)gpio_set_level(PCM5102A_XSMT_GPIO, 0);
    atomic_store_explicit(&xsmt_unmute_after_write, false, memory_order_release);
    ESP_LOGI(TAG, "PCM5102A XSMT ready: GPIO12 LOW (soft-mute)");
}

void i2s_output_soft_mute(bool mute)
{
    if (mute) {
        atomic_store_explicit(&xsmt_unmute_after_write, false, memory_order_release);
        (void)gpio_set_level(PCM5102A_XSMT_GPIO, 0);
    } else {
        /* Defer release until the first complete I2S write succeeds. */
        atomic_store_explicit(&xsmt_unmute_after_write, true, memory_order_release);
    }
}

static _Atomic uint32_t target_volume_q = 50000U; /* RAOP startup default: 0.05 */
static float current_volume = 0.05f;             /* Owned by the I2S output task. */
static _Atomic uint32_t target_transition_q = 1000000U;
static _Atomic bool transition_restart_requested = false;
static float current_transition_gain = 1.0f;      /* Owned by the I2S output task. */
static int32_t volume_buffer[I2S_VOLUME_BUFFER_SAMPLES];
#if defined(CONFIG_ABL_LITE_ENABLE) && CONFIG_ABL_LITE_ENABLE
static abl_lite_t s_abl;
static float abl_buffer[I2S_VOLUME_BUFFER_SAMPLES];
#endif
static uint32_t dither_rng = 0x6D2B79F5U;

static i2s_chan_handle_t tx_handle = NULL;

static inline float dither_uniform(void)
{
    dither_rng = dither_rng * 1664525U + 1013904223U;
    return (float)(dither_rng >> 8) * (1.0f / 16777216.0f);
}

/*
 * Quantize normalized float to a 24-bit signed word, left-aligned in a
 * 32-bit I2S slot. TPDF is applied once at the final output boundary.
 */
static inline void apply_stereo_soft_limiter(float *left, float *right)
{
    const float peak = fmaxf(fabsf(*left), fabsf(*right));
    const float knee = 0.940f;
    const float range = 0.045f; /* asymptotic ceiling: 0.985, V6.9 curve */
    if (peak > knee) {
        const float over = peak - knee;
        const float limited_peak = knee + over / (1.0f + over / range);
        const float linked_gain = limited_peak / peak;
        *left *= linked_gain;
        *right *= linked_gain;
    }
}

static inline int32_t float_to_pcm24_slot(float sample)
{
    if (!isfinite(sample))
        sample = 0.0f;

    if (sample < -1.0f)
        sample = -1.0f;
    else if (sample > 0.99999988f)
        sample = 0.99999988f;

    float scaled = sample * 8388608.0f;
    scaled += dither_uniform() - dither_uniform();

    if (scaled > 8388607.0f)
        scaled = 8388607.0f;
    else if (scaled < -8388608.0f)
        scaled = -8388608.0f;

    const int32_t q24 = (int32_t)lrintf(scaled);
    return (int32_t)((int64_t)q24 * 256);
}

void i2s_output_set_volume(float volume)
{
    if (!isfinite(volume))
        return;

    if (volume < 0.0f)
        volume = 0.0f;
    else if (volume > 1.0f)
        volume = 1.0f;

    const uint32_t q = (uint32_t)(volume * 1000000.0f + 0.5f);
    atomic_store_explicit(&target_volume_q, q, memory_order_release);
}

/*
 * Fade the final output to silence before changing active DSP settings.
 * The output task owns current_transition_gain; control tasks only publish
 * targets. If no stream is playing, no PCM is processed and the fade is a no-op.
 */
void i2s_output_transition_begin(void)
{
    if (!tx_handle)
        return;

    atomic_store_explicit(&target_transition_q, 0U, memory_order_release);
    vTaskDelay(pdMS_TO_TICKS(20));
}

void i2s_output_transition_end(void)
{
    atomic_store_explicit(&target_transition_q, 1000000U, memory_order_release);
}

/* Request a 10 ms fade-in on the first PCM block of a new AirPlay stream. */
void i2s_output_request_fade_in(void)
{
    atomic_store_explicit(&target_transition_q, 1000000U, memory_order_release);
    atomic_store_explicit(&transition_restart_requested, true, memory_order_release);
}

void i2s_output_init(int bck_pin, int ws_pin, int dout_pin)
{
    esp_err_t ret;

    if (!i2s_output_pin_map_valid(bck_pin, ws_pin, dout_pin)) {
        ESP_LOGE(TAG,
                 "Rejected unsafe I2S pin map: BCK=%d WS=%d DOUT=%d; DAC remains muted",
                 bck_pin, ws_pin, dout_pin);
        i2s_output_soft_mute(true);
        return;
    }

    current_volume = 0.05f;
    current_transition_gain = 1.0f;
    atomic_store_explicit(&target_volume_q, 50000U, memory_order_relaxed);
    atomic_store_explicit(&target_transition_q, 1000000U, memory_order_relaxed);
    atomic_store_explicit(&transition_restart_requested, false, memory_order_relaxed);
#if defined(CONFIG_ABL_LITE_ENABLE) && CONFIG_ABL_LITE_ENABLE
    abl_lite_init(&s_abl, 44100.0f);
    {
        abl_lite_config_t abl_cfg;
        abl_lite_default_config(&abl_cfg);
        abl_cfg.enabled = true;
        abl_cfg.threshold_dbfs = (float)CONFIG_ABL_LITE_THRESHOLD_DBFS;
        abl_cfg.split_hz = (float)CONFIG_ABL_LITE_SPLIT_HZ;
        abl_cfg.release_ms = (float)CONFIG_ABL_LITE_RELEASE_MS;
        abl_cfg.rms_limit_enabled = (CONFIG_ABL_LITE_RMS_LIMIT_DBFS < 0);
        abl_cfg.rms_limit_dbfs = (float)CONFIG_ABL_LITE_RMS_LIMIT_DBFS;
        abl_lite_set_config(&s_abl, &abl_cfg);
    }
    ESP_LOGW(TAG, "ABL-lite ENABLED: split=%d Hz, threshold=%d dBFS, look-ahead=2 ms",
             CONFIG_ABL_LITE_SPLIT_HZ, CONFIG_ABL_LITE_THRESHOLD_DBFS);
#endif

    ESP_LOGI(TAG, "Initializing I2S with pins - BCK: %d, WS: %d, DOUT: %d",
             bck_pin, ws_pin, dout_pin);

    i2s_chan_config_t chan_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true;

    ret = i2s_new_channel(&chan_cfg, &tx_handle, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2S channel: %s", esp_err_to_name(ret));
        return;
    }

    i2s_std_config_t std_cfg = {
        .clk_cfg = {
            .sample_rate_hz = 44100,
            .clk_src = I2S_CLK_SRC_XTAL,
            .mclk_multiple = I2S_MCLK_MULTIPLE_256,
        },
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = bck_pin,
            .ws = ws_pin,
            .dout = dout_pin,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };

    ret = i2s_channel_init_std_mode(tx_handle, &std_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize I2S standard mode: %s",
                 esp_err_to_name(ret));
        i2s_del_channel(tx_handle);
        tx_handle = NULL;
        return;
    }

    ret = i2s_channel_enable(tx_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable I2S channel: %s", esp_err_to_name(ret));
        i2s_del_channel(tx_handle);
        tx_handle = NULL;
        return;
    }

    ESP_LOGI(TAG, "I2S initialized successfully; final volume stage enabled");
}

void i2s_output_write_f32(const float *samples, size_t frame_count)
{
    if (!tx_handle) {
        ESP_LOGW(TAG, "I2S not initialized");
        return;
    }
    if (!samples || frame_count == 0) {
        return;
    }

    const float target_volume = (float)atomic_load_explicit(
        &target_volume_q, memory_order_acquire) * 0.000001f;
    const float target_transition = (float)atomic_load_explicit(
        &target_transition_q, memory_order_acquire) * 0.000001f;

    if (atomic_exchange_explicit(
            &transition_restart_requested, false, memory_order_acq_rel)) {
        current_transition_gain = 0.0f;
    }

    size_t frame_offset = 0;
    const size_t chunk_frames_max = I2S_VOLUME_BUFFER_SAMPLES / 2U;
    while (frame_offset < frame_count) {
        size_t chunk_frames = frame_count - frame_offset;
        if (chunk_frames > chunk_frames_max)
            chunk_frames = chunk_frames_max;

#if defined(CONFIG_ABL_LITE_ENABLE) && CONFIG_ABL_LITE_ENABLE
        for (size_t frame = 0; frame < chunk_frames; ++frame) {
            current_volume += I2S_VOLUME_RAMP_ALPHA * (target_volume - current_volume);
            if (target_volume <= 0.0f && current_volume < 0.0001f) current_volume = 0.0f;
            if (current_transition_gain < target_transition) {
                current_transition_gain += 1.0f / (float)I2S_TRANSITION_RAMP_SAMPLES;
                if (current_transition_gain > target_transition) current_transition_gain = target_transition;
            } else if (current_transition_gain > target_transition) {
                current_transition_gain -= 1.0f / (float)I2S_TRANSITION_RAMP_SAMPLES;
                if (current_transition_gain < target_transition) current_transition_gain = target_transition;
            }
            const float output_gain = current_volume * current_transition_gain;
            const size_t sample = (frame_offset + frame) * 2U;
            abl_buffer[frame * 2U] = samples[sample] * output_gain;
            abl_buffer[frame * 2U + 1U] = samples[sample + 1U] * output_gain;
        }
        abl_lite_process(&s_abl, abl_buffer, chunk_frames);
        for (size_t frame = 0; frame < chunk_frames; ++frame) {
            float left = abl_buffer[frame * 2U];
            float right = abl_buffer[frame * 2U + 1U];
            apply_stereo_soft_limiter(&left, &right);
            volume_buffer[frame * 2U] = float_to_pcm24_slot(left);
            volume_buffer[frame * 2U + 1U] = float_to_pcm24_slot(right);
        }
#else
        for (size_t frame = 0; frame < chunk_frames; ++frame) {
            /* Update AirPlay and transition gains once per stereo frame. */
            current_volume += I2S_VOLUME_RAMP_ALPHA *
                (target_volume - current_volume);
            if (target_volume <= 0.0f && current_volume < 0.0001f)
                current_volume = 0.0f;

            if (current_transition_gain < target_transition) {
                current_transition_gain += 1.0f / (float)I2S_TRANSITION_RAMP_SAMPLES;
                if (current_transition_gain > target_transition)
                    current_transition_gain = target_transition;
            } else if (current_transition_gain > target_transition) {
                current_transition_gain -= 1.0f / (float)I2S_TRANSITION_RAMP_SAMPLES;
                if (current_transition_gain < target_transition)
                    current_transition_gain = target_transition;
            }

            const float output_gain = current_volume * current_transition_gain;
            const size_t sample = (frame_offset + frame) * 2U;
            float left = samples[sample] * output_gain;
            float right = samples[sample + 1U] * output_gain;

            /* One stereo-linked soft-knee stage after all float processing. */
            apply_stereo_soft_limiter(&left, &right);

            volume_buffer[frame * 2U] = float_to_pcm24_slot(left);
            volume_buffer[frame * 2U + 1U] = float_to_pcm24_slot(right);
        }
#endif

        if (fabsf(target_volume - current_volume) < 1.0e-7f)
            current_volume = target_volume;

        const size_t chunk_samples = chunk_frames * 2U;
        const size_t chunk_bytes = chunk_samples * sizeof(int32_t);
        size_t bytes_written = 0;
        const esp_err_t ret = i2s_channel_write(
            tx_handle, volume_buffer, chunk_bytes,
            &bytes_written, portMAX_DELAY);

        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "I2S write failed: %s", esp_err_to_name(ret));
            return;
        }
        if (bytes_written != chunk_bytes) {
            ESP_LOGW(TAG, "I2S partial write: %u/%u bytes",
                     (unsigned)bytes_written, (unsigned)chunk_bytes);
            return;
        }

        /* The DAC sees valid clocks/data before XSMT is released. */
        if (atomic_exchange_explicit(
                &xsmt_unmute_after_write, false, memory_order_acq_rel)) {
            (void)gpio_set_level(PCM5102A_XSMT_GPIO, 1);
            ESP_LOGI(TAG, "PCM5102A XSMT HIGH (soft-unmute after first I2S block)");
        }

        frame_offset += chunk_frames;
    }
}

/* Compatibility path for callers that still provide interleaved PCM16. */
void i2s_output_write(const uint8_t *data, size_t len)
{
    if (!data || len == 0 || (len & 0x03U) != 0U) {
        ESP_LOGW(TAG, "Invalid PCM16 I2S buffer: %u bytes", (unsigned)len);
        return;
    }

    const int16_t *pcm = (const int16_t *)data;
    const size_t frames = len / (2U * sizeof(int16_t));
    static float conversion_buffer[I2S_VOLUME_BUFFER_SAMPLES];

    size_t offset = 0;
    while (offset < frames) {
        size_t count = frames - offset;
        if (count > I2S_VOLUME_BUFFER_SAMPLES / 2U)
            count = I2S_VOLUME_BUFFER_SAMPLES / 2U;

        for (size_t i = 0; i < count * 2U; ++i)
            conversion_buffer[i] = (float)pcm[offset * 2U + i] * (1.0f / 32768.0f);

        i2s_output_write_f32(conversion_buffer, count);
        offset += count;
    }
}

void i2s_output_abl_configure(const abl_lite_config_t *cfg)
{
#if defined(CONFIG_ABL_LITE_ENABLE) && CONFIG_ABL_LITE_ENABLE
    if (cfg) abl_lite_set_config(&s_abl, cfg);
#else
    (void)cfg;
#endif
}

void i2s_output_abl_get_stats(float *bass_gr_db, float *rms_gr_db)
{
#if defined(CONFIG_ABL_LITE_ENABLE) && CONFIG_ABL_LITE_ENABLE
    abl_lite_get_stats(&s_abl, bass_gr_db, rms_gr_db);
#else
    if (bass_gr_db) *bass_gr_db = 0.0f;
    if (rms_gr_db) *rms_gr_db = 0.0f;
#endif
}

void i2s_output_deinit(void)
{
    if (tx_handle) {
        i2s_channel_disable(tx_handle);
        i2s_del_channel(tx_handle);
        tx_handle = NULL;
        ESP_LOGI(TAG, "I2S deinitialized");
    }
}
