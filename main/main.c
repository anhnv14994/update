#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "wifi_manager.h"
#include "web_server.h"
#include "i2s_output.h"
#include "esp_raop_receiver.h"
#include "config_manager.h"
#include "dsp_engine.h"
#include "stereo_spatial.h"
#include "dsp_api.h"
#include "web_log.h"
#include "esp_mac.h"
#include "lwip/udp.h"
#include "lwip/dns.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "wled_sync.h"


static const char *TAG = "main";

static httpd_handle_t web_server = NULL;
static raop_handle_t *raop_handle = NULL;
static struct udp_pcb *dns_pcb = NULL;

// The RAOP DSP ring expands decoded PCM16 to float32 after PEQ/Character.
// Spatial, AirPlay gain/fade and final PCM24 packing stay float until I2S.
stereo_spatial_ctx_t *g_stereo_ctx = NULL;


static void dsp_pcm_callback(
    uint8_t *data,
    size_t input_len,
    size_t output_capacity,
    size_t *output_len,
    void *user_ctx)
{
    (void)user_ctx;
    if (!output_len)
        return;

    *output_len = 0U;
    if (!data || input_len < 4U)
        return;

    const esp_err_t err = dsp_engine_process_f32_inplace(
        data, input_len, output_capacity, output_len);
    if (err == ESP_OK)
        return;

    /* Fail-safe format conversion (backwards in-place expansion) so the
     * output callback never interprets PCM16 bytes as float32.
     */
    const size_t frames = input_len / (2U * sizeof(int16_t));
    const size_t required = frames * 2U * sizeof(float);
    if ((input_len & 0x03U) != 0U || required > output_capacity)
        return;

    for (size_t frame = frames; frame > 0U; --frame) {
        const size_t index = frame - 1U;
        int16_t left_q15;
        int16_t right_q15;
        memcpy(&left_q15, data + index * 4U, sizeof(left_q15));
        memcpy(&right_q15, data + index * 4U + sizeof(left_q15), sizeof(right_q15));

        const float left = (float)left_q15 * (1.0f / 32768.0f);
        const float right = (float)right_q15 * (1.0f / 32768.0f);
        memcpy(data + index * 8U, &left, sizeof(left));
        memcpy(data + index * 8U + sizeof(left), &right, sizeof(right));
    }
    *output_len = required;
}

static void audio_output_callback(const uint8_t *data, size_t len, void *user_data)
{
    (void)user_data;

    if (!data || len == 0U || (len % (2U * sizeof(float))) != 0U)
        return;

    /* V7.0 DSP ring publishes normalized interleaved float32 stereo. */
    float *samples = (float *)(uintptr_t)data;
    const size_t frames = len / (2U * sizeof(float));

    if (g_stereo_ctx)
        stereo_spatial_process_f32(g_stereo_ctx, samples, frames);

    i2s_output_write_f32(samples, frames);
}

static float raop_volume_to_linear_gain(float volume)
{
    if (!isfinite(volume) || volume <= 0.0f)
        return 0.0f;
    if (volume >= 1.0f)
        return 1.0f;

    /* RAOP callback is normalized over -30..0 dB, not linear amplitude. */
    const float volume_db = 30.0f * (volume - 1.0f);
    return powf(10.0f, volume_db / 20.0f);
}

static void raop_volume_callback(float volume, void *user_ctx)
{
    (void)user_ctx;

    const float linear_gain = raop_volume_to_linear_gain(volume);
    (void)dsp_engine_set_output_volume(linear_gain);
    /* Same linear amplitude gain is applied after Stereo Spatial at I2S. */
    i2s_output_set_volume(linear_gain);
}

static void raop_event_handler(raop_event_t event, void *event_data, void *user_ctx)
{
    switch (event) {
        case RAOP_EVENT_CONNECTED:
            ESP_LOGI(TAG, "AirPlay: client connected");
            break;
        case RAOP_EVENT_DISCONNECTED:
            i2s_output_soft_mute(true);
            ESP_LOGI(TAG, "AirPlay: client disconnected");
            break;
        case RAOP_EVENT_BUFFERING:
            ESP_LOGI(TAG, "AirPlay: buffering");
            break;
        case RAOP_EVENT_PLAYING:
            ESP_LOGI(TAG, "AirPlay: playing");
            dsp_engine_request_stream_reset();
            if (g_stereo_ctx)
                stereo_spatial_request_stream_reset(g_stereo_ctx);
            i2s_output_request_fade_in();
            /* Release PCM5102A hardware mute only after valid I2S data is written. */
            i2s_output_soft_mute(false);
            break;
        case RAOP_EVENT_PAUSED:
            i2s_output_soft_mute(true);
            ESP_LOGI(TAG, "AirPlay: paused");
            break;
        case RAOP_EVENT_STOPPED:
            i2s_output_soft_mute(true);
            ESP_LOGI(TAG, "AirPlay: stopped");
            break;
        case RAOP_EVENT_VOLUME: {
            float volume = *(float *)event_data;
            ESP_LOGI(TAG, "AirPlay: volume %.2f", volume);
            break;
        }
        case RAOP_EVENT_METADATA: {
            raop_metadata_t *meta = (raop_metadata_t *)event_data;
            ESP_LOGI(TAG, "AirPlay: %s - %s", meta->artist, meta->title);
            break;
        }
        case RAOP_EVENT_ARTWORK: {
            raop_artwork_t *art = (raop_artwork_t *)event_data;
            ESP_LOGI(TAG, "AirPlay: artwork %zu bytes", art->len);
            break;
        }
        case RAOP_EVENT_PROGRESS: {
            raop_progress_t *progress = (raop_progress_t *)event_data;
            ESP_LOGI(TAG, "AirPlay: progress %lu/%lu ms",
                     progress->current_ms, progress->total_ms);
            break;
        }
        case RAOP_EVENT_STALLED:
            ESP_LOGW(TAG, "AirPlay: stream stalled");
            break;
        default:
            break;
    }
}

static void start_airplay_receiver(const app_config_t *app_config)
{
    ESP_LOGI(TAG, "WLED enabled: %d, host: %s, port: %u",
             app_config->wled_enabled, app_config->wled_host, app_config->wled_port);

    if (app_config->wled_enabled) {
        wled_sync_config_t wled_cfg = {
            .dest_host    = app_config->wled_host,
            .dest_port    = app_config->wled_port,
            .channel_mode = (wled_channel_mode_t)app_config->wled_channel,
        };
        esp_err_t err = wled_sync_init(&wled_cfg);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "WLED sync init failed: %s — continuing without it",
                     esp_err_to_name(err));
        }
    }

    raop_config_t config = {
        .device_name     = app_config->device_name,
        .volume_mode     = RAOP_VOLUME_HARDWARE,
        .mdns_mode       = RAOP_MDNS_MANAGED,
        .audio_output_cb = audio_output_callback,
        .event_cb        = raop_event_handler,
        .volume_cb       = raop_volume_callback,
        .pcm_tap_cb      = dsp_pcm_callback,
    };

    esp_err_t err = raop_init(&config, &raop_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start AirPlay: %s", esp_err_to_name(err));
        return;
    }

    ESP_LOGI(TAG, "AirPlay receiver started: %s", raop_get_device_name(raop_handle));
}

static void dns_recv_callback(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                              const ip_addr_t *addr, u16_t port)
{
    if (p->len < 12) {
        pbuf_free(p);
        return;
    }

    // Simple DNS response - redirect everything to 192.168.4.1
    uint8_t *dns_query = (uint8_t *)p->payload;

    // Build DNS response
    struct pbuf *out = pbuf_alloc(PBUF_TRANSPORT, p->len + 16, PBUF_RAM);
    if (out) {
        uint8_t *resp = (uint8_t *)out->payload;

        // Copy query header
        memcpy(resp, dns_query, 12);

        // Set response flags
        resp[2] = 0x81; // Response, no error
        resp[3] = 0x80;
        resp[7] = 0x01; // 1 answer

        // Copy question section
        memcpy(resp + 12, dns_query + 12, p->len - 12);

        // Add answer section (point to our IP: 192.168.4.1)
        uint16_t offset = p->len;
        resp[offset++] = 0xc0; // Pointer to name
        resp[offset++] = 0x0c;
        resp[offset++] = 0x00; // Type A
        resp[offset++] = 0x01;
        resp[offset++] = 0x00; // Class IN
        resp[offset++] = 0x01;
        resp[offset++] = 0x00; // TTL
        resp[offset++] = 0x00;
        resp[offset++] = 0x00;
        resp[offset++] = 0x3c;
        resp[offset++] = 0x00; // Data length
        resp[offset++] = 0x04;
        resp[offset++] = 192;  // IP: 192.168.4.1
        resp[offset++] = 168;
        resp[offset++] = 4;
        resp[offset++] = 1;

        udp_sendto(pcb, out, addr, port);
        pbuf_free(out);
    }

    pbuf_free(p);
}

static void start_dns_server(void)
{
    if (dns_pcb) return;
    dns_pcb = udp_new();
    if (dns_pcb) {
        if (udp_bind(dns_pcb, IP_ADDR_ANY, 53) == ERR_OK) {
            udp_recv(dns_pcb, dns_recv_callback, NULL);
            ESP_LOGI(TAG, "DNS server started on port 53");
        } else {
            udp_remove(dns_pcb);
            dns_pcb = NULL;
            ESP_LOGE(TAG, "Failed to bind captive portal DNS server");
        }
    } else {
        ESP_LOGE(TAG, "Failed to allocate captive portal DNS PCB");
    }
}

static void mark_ota_valid_after_startup(bool web_ready, bool airplay_ready)
{
    if (!web_ready || !airplay_ready) {
        ESP_LOGW(TAG, "OTA image remains pending verification (web=%d airplay=%d)",
                 web_ready ? 1 : 0, airplay_ready ? 1 : 0);
        return;
    }

    esp_ota_img_states_t ota_state;
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (!running ||
        esp_ota_get_state_partition(running, &ota_state) != ESP_OK ||
        ota_state != ESP_OTA_IMG_PENDING_VERIFY) {
        return;
    }

    esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
    if (err == ESP_OK)
        ESP_LOGI(TAG, "OTA image marked valid after web/network services started");
    else
        ESP_LOGE(TAG, "Failed to confirm OTA image: %s", esp_err_to_name(err));
}

void app_main(void)
{
    esp_err_t ret;

    /* Hold PCM5102A in hardware soft-mute before NVS, DSP, or I2S startup. */
    i2s_output_soft_mute_init();

    ESP_LOGI(TAG, "ESP AirPlay Receiver starting...");

    // Initialize NVS
    ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    web_log_init();
    app_config_t app_config = {0};
    config_manager_load(&app_config);

    // Initialize DSP engine (loads presets + active selection from NVS)
    dsp_engine_init();

    // Initialize Stereo Spatial once, after NVS/DSP initialization.
    g_stereo_ctx = stereo_spatial_init(44100);
    if (!g_stereo_ctx) {
        ESP_LOGE(TAG, "Failed to initialize stereo spatial");
    }

    // Initialize I2S output
    i2s_output_init(app_config.bck_pin, app_config.ws_pin, app_config.dout_pin);

    // Initialize WiFi
    ESP_LOGI(TAG, "About to initialize WiFi manager...");
    wifi_manager_init();
    ESP_LOGI(TAG, "WiFi manager initialized");

    /* Wait for STA, but stop waiting as soon as the WiFi manager gives up
     * and returns to its setup AP. The portal must work in either path. */
    if (!wifi_manager_is_ap_mode()) {
        ESP_LOGI(TAG, "Waiting for WiFi connection...");
        int retry = 0;
        while (!wifi_manager_is_connected() &&
               !wifi_manager_is_ap_mode() && retry < 240) {
            vTaskDelay(pdMS_TO_TICKS(500));
            retry++;

            if (wifi_manager_is_connected() || wifi_manager_is_ap_mode())
                break;

            if (retry % 4 == 0) {
                ESP_LOGI(TAG, "Still waiting for IP... (%d/120)", retry / 2);
            }
        }

        if (!wifi_manager_is_connected() && !wifi_manager_is_ap_mode()) {
            ESP_LOGW(TAG, "WiFi still unavailable; background reconnect remains active");
        }
    }

    if (wifi_manager_is_ap_mode()) {
        start_dns_server();
        ESP_LOGI(TAG, "Captive portal DNS server started (AP mode)");
    }

    // Start web server for configuration and register all feature routes.
    web_server = web_server_start();
    bool web_server_ready = false;

    if (!web_server) {
        ESP_LOGE(TAG, "Web server unavailable; /log and /dsp routes not registered");
    } else {
        esp_err_t log_err = web_log_register(web_server);
        if (log_err != ESP_OK) {
            ESP_LOGE(TAG, "Web log registration failed: %s", esp_err_to_name(log_err));
        }

        esp_err_t dsp_err = dsp_api_register(web_server);
        if (dsp_err != ESP_OK) {
            ESP_LOGE(TAG, "DSP API registration failed: %s", esp_err_to_name(dsp_err));
        }
        web_server_ready = (log_err == ESP_OK && dsp_err == ESP_OK);
    }
    bool airplay_started = false;

    // Wait for WiFi connection (give it some time)
    ESP_LOGI(TAG, "Waiting for network...");
    vTaskDelay(pdMS_TO_TICKS(2000));

    // Wait for WiFi connection with proper timeout
    if (!wifi_manager_is_ap_mode()) {

        if (wifi_manager_is_connected()) {
            ESP_LOGI(TAG, "Connected! IP: %s", wifi_manager_get_ip());

            // Give network a moment to stabilize
            vTaskDelay(pdMS_TO_TICKS(1000));

            // Now start AirPlay receiver
            start_airplay_receiver(&app_config);
            airplay_started = (raop_handle != NULL);
        } else {
            ESP_LOGW(TAG, "WiFi is not connected yet; reconnect will continue in background");
        }
    }

    ESP_LOGI(TAG, "System ready!");
    /* In setup AP mode the web portal is the intended ready service. In STA
     * mode, require the RAOP receiver too before confirming an OTA image. */
    mark_ota_valid_after_startup(
        web_server_ready,
        wifi_manager_is_ap_mode() || airplay_started);

    if (wifi_manager_is_connected()) {
        ESP_LOGI(TAG, "Connected to WiFi");
        ESP_LOGI(TAG, "IP Address: %s", wifi_manager_get_ip());
        ESP_LOGI(TAG, "Ready to receive AirPlay streams!");
    }

    // Main loop - could add status monitoring here
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10000));

        /*
         * A delayed WiFi recovery must still bring AirPlay online. Previously,
         * missing the initial 120-second window left the receiver stopped forever.
         */
        if (!airplay_started && !wifi_manager_is_ap_mode() &&
            wifi_manager_is_connected()) {
            ESP_LOGI(TAG, "WiFi recovered after startup wait; starting AirPlay...");
            vTaskDelay(pdMS_TO_TICKS(1000));
            start_airplay_receiver(&app_config);
            airplay_started = (raop_handle != NULL);
            mark_ota_valid_after_startup(web_server_ready, airplay_started);
        }

        // Periodic status log
        ESP_LOGI(TAG, "Status: WiFi=%s, IP=%s",
                 wifi_manager_is_connected() ? "Connected" : "Disconnected",
                 wifi_manager_get_ip());
    }
}