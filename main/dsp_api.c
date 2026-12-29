#include "dsp_api.h"
#include "dsp_engine.h"
#include "analog_device_model.h"
#include "stereo_spatial.h"
#include "i2s_output.h"
#include "esp_log.h"
#include "cJSON.h"
#include "nvs.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern stereo_spatial_ctx_t *g_stereo_ctx;
void stereo_spatial_get_config(const stereo_spatial_ctx_t *ctx, stereo_spatial_config_t *cfg);

static const char *TAG = "dsp_api";
static TaskHandle_t s_character_profile_save_task = NULL;
#define CHARACTER_PROFILE_SAVE_DEBOUNCE_MS 650U

#define DSP_OPTIONS_MAGIC   0x4453504FU /* "DSPO" */
#define DSP_OPTIONS_VERSION 6U
#define DSP_OPTIONS_NS      "dsp_opts"

#define DSP_HF_V2_MAGIC      0x48465632U /* "HFV2" */
#define DSP_HF_V2_VERSION    1U

#define DSP_CHARACTER_V8_MAGIC   0x56384338U /* "V8C8" */
#define DSP_CHARACTER_V8_VERSION 2U
#define DSP_CHARACTER_DENSITY_MAGIC 0x48443233U /* "HD23" */
#define DSP_CHARACTER_DENSITY_VERSION 1U

#define DSP_ANALOG_MODEL_MAGIC   0x41444D31U /* "ADM1" */
#define DSP_ANALOG_MODEL_VERSION 3U
#define DSP_ANALOG_MODEL_KEY     "analog_model"

static bool analog_model_id_supported(int model)
{
    return model == DSP_ANALOG_DEVICE_NATURAL ||
           model == DSP_ANALOG_DEVICE_ECC83_TRIODE;
}

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t model;
    uint8_t reserved;
} dsp_analog_model_blob_t;

static esp_err_t load_analog_device_model(void)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(DSP_OPTIONS_NS, NVS_READONLY, &nvs);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return dsp_engine_set_analog_device_model(
            DSP_ANALOG_DEVICE_NATURAL);
    }
    if (err != ESP_OK) {
        (void)dsp_engine_set_analog_device_model(
            DSP_ANALOG_DEVICE_NATURAL);
        return err;
    }

    dsp_analog_model_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    size_t length = sizeof(blob);
    err = nvs_get_blob(nvs, DSP_ANALOG_MODEL_KEY, &blob, &length);
    nvs_close(nvs);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return dsp_engine_set_analog_device_model(
            DSP_ANALOG_DEVICE_NATURAL);
    }
    if (err != ESP_OK || length != sizeof(blob) ||
        blob.magic != DSP_ANALOG_MODEL_MAGIC ||
        blob.model >= DSP_ANALOG_DEVICE_MAX) {
        ESP_LOGW(TAG, "Analog Device Model NVS invalid; using Natural");
        return dsp_engine_set_analog_device_model(DSP_ANALOG_DEVICE_NATURAL);
    }

    /*
     * v1/v2 may contain the retired JFET Class-A ID 3.
     * Preserve only Triode (ID 1); map every retired/unknown profile to Natural.
     * v3 accepts only Natural (0) and Triode (1).
     */
    int selected_model = DSP_ANALOG_DEVICE_NATURAL;
    if (blob.version == 1U || blob.version == 2U) {
        if (blob.model == DSP_ANALOG_DEVICE_ECC83_TRIODE) {
            selected_model = DSP_ANALOG_DEVICE_ECC83_TRIODE;
        }
    } else if (blob.version == DSP_ANALOG_MODEL_VERSION &&
               analog_model_id_supported(blob.model)) {
        selected_model = blob.model;
    } else {
        ESP_LOGW(TAG, "Analog Device Model version/ID retired; using Natural");
    }

    return dsp_engine_set_analog_device_model(
        (dsp_analog_device_model_t)selected_model);
}

static esp_err_t save_analog_device_model(dsp_analog_device_model_t model)
{
    if (!analog_model_id_supported((int)model))
        return ESP_ERR_INVALID_ARG;

    nvs_handle_t nvs;
    esp_err_t err = nvs_open(DSP_OPTIONS_NS, NVS_READWRITE, &nvs);
    if (err != ESP_OK)
        return err;

    dsp_analog_model_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = DSP_ANALOG_MODEL_MAGIC;
    blob.version = DSP_ANALOG_MODEL_VERSION;
    blob.model = (uint8_t)model;

    err = nvs_set_blob(nvs, DSP_ANALOG_MODEL_KEY, &blob, sizeof(blob));
    if (err == ESP_OK)
        err = nvs_commit(nvs);
    nvs_close(nvs);
    return err;
}

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t p1_enabled;
    uint8_t p1_strength_pct;
    uint8_t p2_enabled;
    uint8_t p2_strength_pct;
    uint8_t p3_enabled;
    uint8_t p3_budget_pct;
    uint8_t p3_max_reduction_pct;
} dsp_character_v8_options_blob_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t h2_density_x100;
    uint16_t h3_density_x100;
} dsp_character_density_blob_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t soft_decision_enabled;
    uint8_t stereo_link_enabled;
    uint8_t spectral_flux_enabled;
} dsp_hf_v2_options_blob_t;

#define DSP_CHARACTER_PROFILE_MAGIC   0x43505246U /* "CPRF" */
#define DSP_CHARACTER_PROFILE_VERSION 1U

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t mode;
    dsp_character_t character;
    uint8_t hf_a_enabled;
    uint8_t hf_b_enabled;
    uint8_t hf_a_strength_pct;
    uint8_t hf_b_strength_pct;
    dsp_character_hf_v2_t hf_v2;
    uint8_t dynamic_loudness_enabled;
    uint8_t dynamic_bass_max_db;
    uint8_t spatial_mode;
    uint8_t enable_width_eq;
    uint8_t enable_decorrelator;
    dsp_character_v8_config_t v8;
    uint8_t p3_meter_enabled;
    uint8_t dynamic_reference_spl_db;
    uint32_t dynamic_reference_gain_q;
} dsp_character_profile_blob_t;

static const dsp_character_hf_v2_t DSP_HF_V2_DEFAULTS = {
    .soft_decision_enabled = true,
    .stereo_link_enabled = true,
    .spectral_flux_enabled = false
};

static void character_v8_defaults_for_mode(
    dsp_character_mode_t mode,
    dsp_character_v8_config_t *config)
{
    if (!config)
        return;

    memset(config, 0, sizeof(*config));
    /* P1/P2 gently manage Character-generated H2/H3; P3 stays OFF.
     * Strength is intentionally lower than the former experimental presets. */
    config->p3_budget_pct = 80U;
    config->p3_max_reduction_pct = 0U;
    if (mode == DSP_CHARACTER_NEARFIELD) {
        config->p1_enabled = true;
        config->p1_strength_pct = 20U;
        config->p2_enabled = true;
        config->p2_strength_pct = 20U;
    } else if (mode == DSP_CHARACTER_ROOM) {
        config->p1_enabled = true;
        config->p1_strength_pct = 40U;
        config->p2_enabled = true;
        config->p2_strength_pct = 40U;
    } else {
        config->p1_strength_pct = 40U;
        config->p2_strength_pct = 40U;
    }
}

static bool character_v8_options_valid(
    const dsp_character_v8_options_blob_t *blob)
{
    return blob &&
        blob->magic == DSP_CHARACTER_V8_MAGIC &&
        (blob->version == 1U || blob->version == DSP_CHARACTER_V8_VERSION) &&
        blob->p1_enabled <= 1U &&
        blob->p1_strength_pct <= 100U &&
        blob->p2_enabled <= 1U &&
        blob->p2_strength_pct <= 100U &&
        blob->p3_enabled <= 1U &&
        blob->p3_budget_pct >= 5U &&
        blob->p3_budget_pct <= 80U &&
        blob->p3_max_reduction_pct <= 50U;
}

static esp_err_t save_character_v8_options_for(
    dsp_preset_id_t id,
    const dsp_character_v8_config_t *config)
{
    if (id < 0 || id >= DSP_NUM_PRESETS || !config ||
        config->p1_strength_pct > 100U ||
        config->p2_strength_pct > 100U ||
        config->p3_budget_pct < 5U || config->p3_budget_pct > 80U ||
        config->p3_max_reduction_pct > 50U)
        return ESP_ERR_INVALID_ARG;

    dsp_character_v8_options_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = DSP_CHARACTER_V8_MAGIC;
    blob.version = DSP_CHARACTER_V8_VERSION;
    blob.p1_enabled = config->p1_enabled ? 1U : 0U;
    blob.p1_strength_pct = config->p1_strength_pct;
    blob.p2_enabled = config->p2_enabled ? 1U : 0U;
    blob.p2_strength_pct = config->p2_strength_pct;
    blob.p3_enabled = config->p3_enabled ? 1U : 0U;
    blob.p3_budget_pct = config->p3_budget_pct;
    blob.p3_max_reduction_pct = config->p3_max_reduction_pct;

    nvs_handle_t nvs;
    esp_err_t err = nvs_open(DSP_OPTIONS_NS, NVS_READWRITE, &nvs);
    if (err != ESP_OK)
        return err;

    char key[8];
    snprintf(key, sizeof(key), "v8_%d", (int)id);
    err = nvs_set_blob(nvs, key, &blob, sizeof(blob));
    if (err == ESP_OK)
        err = nvs_commit(nvs);
    nvs_close(nvs);
    return err;
}

static esp_err_t save_character_v8_options(dsp_preset_id_t id)
{
    dsp_character_v8_config_t config;
    esp_err_t err = dsp_engine_get_character_v8_config(&config);
    return (err == ESP_OK)
        ? save_character_v8_options_for(id, &config) : err;
}

static bool character_density_value_valid(uint16_t value)
{
    return value == 400U;
}

/* Character density is fixed in DSP at 4x; legacy den_* NVS blobs are ignored. */
static esp_err_t save_character_density_options_for(
    dsp_preset_id_t id, const dsp_character_density_t *density)
{
    if (id < 0 || id >= DSP_NUM_PRESETS || !density ||
        !character_density_value_valid(density->h2_density_x100) ||
        !character_density_value_valid(density->h3_density_x100))
        return ESP_ERR_INVALID_ARG;
    return ESP_OK;
}

static esp_err_t save_character_density_options(dsp_preset_id_t id)
{
    return (id >= 0 && id < DSP_NUM_PRESETS) ? ESP_OK : ESP_ERR_INVALID_ARG;
}

static esp_err_t load_character_density_options(dsp_preset_id_t id)
{
    /* Do not restore obsolete 1x/2x/3x/4x preset values. DSP always runs 4x. */
    return (id >= 0 && id < DSP_NUM_PRESETS) ? ESP_OK : ESP_ERR_INVALID_ARG;
}

static esp_err_t load_character_v8_options(dsp_preset_id_t id)
{
    if (id < 0 || id >= DSP_NUM_PRESETS)
        return ESP_ERR_INVALID_ARG;

    esp_err_t density_err = load_character_density_options(id);
    if (density_err != ESP_OK)
        return density_err;

    char key[8];
    snprintf(key, sizeof(key), "v8_%d", (int)id);

    nvs_handle_t nvs;
    esp_err_t err = nvs_open(DSP_OPTIONS_NS, NVS_READONLY, &nvs);
    size_t len = 0U;
    if (err == ESP_OK) {
        err = nvs_get_blob(nvs, key, NULL, &len);
        if (err == ESP_OK && len == sizeof(dsp_character_v8_options_blob_t)) {
            dsp_character_v8_options_blob_t blob;
            size_t read_len = sizeof(blob);
            err = nvs_get_blob(nvs, key, &blob, &read_len);
            nvs_close(nvs);
            if (err == ESP_OK && read_len == sizeof(blob) &&
                character_v8_options_valid(&blob)) {
                const dsp_character_v8_config_t config = {
                    .p1_enabled = blob.p1_enabled != 0U,
                    .p1_strength_pct = blob.p1_strength_pct,
                    .p2_enabled = blob.p2_enabled != 0U,
                    .p2_strength_pct = blob.p2_strength_pct,
                    .p3_enabled = blob.p3_enabled != 0U,
                    .p3_budget_pct = blob.p3_budget_pct,
                    .p3_max_reduction_pct = blob.p3_max_reduction_pct
                };

                /* V8.0 stored profile reducers ON; V8.1 stored the new profile
                 * defaults OFF. In both versions, the exact factory tuple is
                 * profile-managed (manual UI edits switch Character to Custom).
                 * Migrate only those exact Tube/British tuples. Any custom values
                 * remain untouched. */
                dsp_character_t character = { .mode = DSP_CHARACTER_CUSTOM };
                (void)dsp_engine_get_character(&character);
                const bool tube_tuple =
                    config.p1_strength_pct == 40U &&
                    config.p2_strength_pct == 40U &&
                    config.p3_budget_pct == 40U &&
                    config.p3_max_reduction_pct == 10U;
                const bool british_tuple =
                    config.p1_strength_pct == 60U &&
                    config.p2_strength_pct == 60U &&
                    config.p3_budget_pct == 32U &&
                    config.p3_max_reduction_pct == 15U;
                const bool old_tube_defaults =
                    blob.version == 1U && character.mode == DSP_CHARACTER_NEARFIELD && tube_tuple &&
                    ((!config.p1_enabled && !config.p2_enabled && !config.p3_enabled) ||
                     (config.p1_enabled && config.p2_enabled && config.p3_enabled));
                const bool old_british_defaults =
                    blob.version == 1U && character.mode == DSP_CHARACTER_ROOM && british_tuple &&
                    ((!config.p1_enabled && !config.p2_enabled && !config.p3_enabled) ||
                     (config.p1_enabled && config.p2_enabled && config.p3_enabled));
                if (old_tube_defaults || old_british_defaults) {
                    dsp_character_v8_config_t defaults;
                    character_v8_defaults_for_mode(character.mode, &defaults);
                    const esp_err_t apply_err =
                        dsp_engine_set_character_v8_config(&defaults);
                    if (apply_err != ESP_OK)
                        return apply_err;
                    const esp_err_t save_err =
                        save_character_v8_options_for(id, &defaults);
                    if (save_err != ESP_OK)
                        ESP_LOGW(TAG, "Preset %d V8 profile migration could not persist: %s",
                                 (int)id, esp_err_to_name(save_err));
                    else
                        ESP_LOGI(TAG,
                                 "Preset %d V8 profile defaults migrated: P1=%u P2=%u P3=OFF",
                                 (int)id,
                                 defaults.p1_enabled ? defaults.p1_strength_pct : 0U,
                                 defaults.p2_enabled ? defaults.p2_strength_pct : 0U);
                    return ESP_OK;
                }

                const esp_err_t apply_err =
                    dsp_engine_set_character_v8_config(&config);
                if (apply_err != ESP_OK)
                    return apply_err;

                /* Upgrade user-custom V1 blobs without changing their values. */
                if (blob.version != DSP_CHARACTER_V8_VERSION) {
                    const esp_err_t save_err =
                        save_character_v8_options_for(id, &config);
                    if (save_err != ESP_OK)
                        ESP_LOGW(TAG, "Preset %d V8 options version migration failed: %s",
                                 (int)id, esp_err_to_name(save_err));
                    else
                        ESP_LOGI(TAG, "Preset %d V8 options upgraded to version %u",
                                 (int)id, DSP_CHARACTER_V8_VERSION);
                }
                return ESP_OK;
            }
            ESP_LOGW(TAG, "Preset %d V8 options invalid; using mode defaults",
                     (int)id);
        } else {
            nvs_close(nvs);
            if (err != ESP_ERR_NVS_NOT_FOUND && err != ESP_OK) {
                ESP_LOGW(TAG, "Preset %d V8 options read failed: %s",
                         (int)id, esp_err_to_name(err));
                return err;
            }
            if (err == ESP_OK && len != sizeof(dsp_character_v8_options_blob_t))
                ESP_LOGW(TAG, "Preset %d V8 options size invalid; using mode defaults",
                         (int)id);
        }
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        return err;
    }

    dsp_character_t character = { .mode = DSP_CHARACTER_CUSTOM };
    (void)dsp_engine_get_character(&character);
    dsp_character_v8_config_t defaults;
    character_v8_defaults_for_mode(character.mode, &defaults);
    err = dsp_engine_set_character_v8_config(&defaults);
    if (err != ESP_OK)
        return err;

    /* First V8 boot for this preset: materialize profile defaults in NVS. */
    const esp_err_t save_err = save_character_v8_options_for(id, &defaults);
    if (save_err != ESP_OK) {
        ESP_LOGW(TAG, "Preset %d V8 defaults active but not persisted: %s",
                 (int)id, esp_err_to_name(save_err));
    } else {
        ESP_LOGI(TAG,
                 "Preset %d V8 defaults loaded for Character mode %d: P1=%u P2=%u P3=%u",
                 (int)id, (int)character.mode,
                 defaults.p1_enabled ? defaults.p1_strength_pct : 0U,
                 defaults.p2_enabled ? defaults.p2_strength_pct : 0U,
                 defaults.p3_enabled ? 1U : 0U);
    }
    return ESP_OK;
}

static esp_err_t save_hf_v2_options_for(
    dsp_preset_id_t id, const dsp_character_hf_v2_t *config)
{
    if (id < 0 || id >= DSP_NUM_PRESETS || !config)
        return ESP_ERR_INVALID_ARG;

    dsp_hf_v2_options_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = DSP_HF_V2_MAGIC;
    blob.version = DSP_HF_V2_VERSION;
    blob.soft_decision_enabled = config->soft_decision_enabled ? 1U : 0U;
    blob.stereo_link_enabled = config->stereo_link_enabled ? 1U : 0U;
    blob.spectral_flux_enabled = config->spectral_flux_enabled ? 1U : 0U;

    nvs_handle_t nvs;
    esp_err_t err = nvs_open(DSP_OPTIONS_NS, NVS_READWRITE, &nvs);
    if (err != ESP_OK)
        return err;

    char key[8];
    snprintf(key, sizeof(key), "h2_%d", (int)id);
    err = nvs_set_blob(nvs, key, &blob, sizeof(blob));
    if (err == ESP_OK)
        err = nvs_commit(nvs);
    nvs_close(nvs);
    return err;
}

static esp_err_t save_hf_v2_options(dsp_preset_id_t id)
{
    dsp_character_hf_v2_t config;
    esp_err_t err = dsp_engine_get_character_hf_v2(&config);
    return (err == ESP_OK) ? save_hf_v2_options_for(id, &config) : err;
}

static esp_err_t load_hf_v2_options(dsp_preset_id_t id)
{
    if (id < 0 || id >= DSP_NUM_PRESETS)
        return ESP_ERR_INVALID_ARG;

    nvs_handle_t nvs;
    esp_err_t err = nvs_open(DSP_OPTIONS_NS, NVS_READONLY, &nvs);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        (void)dsp_engine_set_character_hf_v2(&DSP_HF_V2_DEFAULTS);
        return ESP_OK;
    }
    if (err != ESP_OK)
        return err;

    char key[8];
    snprintf(key, sizeof(key), "h2_%d", (int)id);
    size_t len = 0U;
    err = nvs_get_blob(nvs, key, NULL, &len);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(nvs);
        (void)dsp_engine_set_character_hf_v2(&DSP_HF_V2_DEFAULTS);
        return ESP_OK;
    }
    if (err != ESP_OK) {
        nvs_close(nvs);
        return err;
    }

    if (len != sizeof(dsp_hf_v2_options_blob_t)) {
        nvs_close(nvs);
        ESP_LOGW(TAG, "Preset %d HF V2 options size invalid; defaults applied",
                 (int)id);
        (void)dsp_engine_set_character_hf_v2(&DSP_HF_V2_DEFAULTS);
        return ESP_OK;
    }

    dsp_hf_v2_options_blob_t blob;
    size_t read_len = sizeof(blob);
    err = nvs_get_blob(nvs, key, &blob, &read_len);
    nvs_close(nvs);
    if (err != ESP_OK || read_len != sizeof(blob) ||
        blob.magic != DSP_HF_V2_MAGIC || blob.version != DSP_HF_V2_VERSION ||
        blob.soft_decision_enabled > 1U ||
        blob.stereo_link_enabled > 1U ||
        blob.spectral_flux_enabled > 1U) {
        ESP_LOGW(TAG, "Preset %d HF V2 options invalid; defaults applied",
                 (int)id);
        (void)dsp_engine_set_character_hf_v2(&DSP_HF_V2_DEFAULTS);
        return ESP_OK;
    }

    const dsp_character_hf_v2_t config = {
        .soft_decision_enabled = blob.soft_decision_enabled != 0U,
        .stereo_link_enabled = blob.stereo_link_enabled != 0U,
        .spectral_flux_enabled = blob.spectral_flux_enabled != 0U
    };
    return dsp_engine_set_character_hf_v2(&config);
}

/* Exact V1 layout kept for in-place migration of existing NVS records. */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t hf_a_enabled;
    uint8_t hf_b_enabled;
    uint8_t hf_a_strength_pct;
    uint8_t hf_b_strength_pct;
    uint8_t dynamic_loudness_enabled;
    uint8_t spatial_mode;
    uint8_t enable_width_eq;
    uint8_t enable_decorrelator;
} dsp_preset_options_v1_blob_t;

/* V2 was used briefly before DSP master bypass was added to the snapshot. */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t hf_a_enabled;
    uint8_t hf_b_enabled;
    uint8_t hf_a_strength_pct;
    uint8_t hf_b_strength_pct;
    uint8_t dynamic_loudness_enabled;
    uint8_t spatial_mode;
    uint8_t enable_width_eq;
    uint8_t enable_decorrelator;
    uint8_t character_stage_mask;
    uint8_t character_feature_mask;
    dsp_character_t character;
} dsp_preset_options_v2_blob_t;

/* Exact V3 layout for migration. V4 keeps the same binary layout. */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t dsp_enabled;
    uint8_t hf_a_enabled;
    uint8_t hf_b_enabled;
    uint8_t hf_a_strength_pct;
    uint8_t hf_b_strength_pct;
    uint8_t dynamic_loudness_enabled;
    uint8_t spatial_mode;
    uint8_t enable_width_eq;
    uint8_t enable_decorrelator;
    uint8_t character_stage_mask;
    uint8_t character_feature_mask;
    dsp_character_t character;
} dsp_preset_options_v3_blob_t;

/* Exact V5 layout for migration from the previous adaptive-bass firmware. */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t dsp_enabled;
    uint8_t hf_a_enabled;
    uint8_t hf_b_enabled;
    uint8_t hf_a_strength_pct;
    uint8_t hf_b_strength_pct;
    uint8_t dynamic_loudness_enabled;
    uint8_t spatial_mode;
    uint8_t enable_width_eq;
    uint8_t enable_decorrelator;
    uint8_t character_stage_mask;
    uint8_t character_feature_mask;
    dsp_character_t character;
    uint8_t dynamic_bass_max_db;
} dsp_preset_options_v5_blob_t;

/* V6 adds a per-preset 1 kHz SPL calibration point and its effective gain. */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t dsp_enabled;
    uint8_t hf_a_enabled;
    uint8_t hf_b_enabled;
    uint8_t hf_a_strength_pct;
    uint8_t hf_b_strength_pct;
    uint8_t dynamic_loudness_enabled;
    uint8_t spatial_mode;
    uint8_t enable_width_eq;
    uint8_t enable_decorrelator;
    uint8_t character_stage_mask;
    uint8_t character_feature_mask;
    dsp_character_t character;
    uint8_t dynamic_bass_max_db;
    uint8_t dynamic_reference_spl_db; /* 0 = estimated fallback, otherwise 35..80 dB SPL */
    uint32_t dynamic_reference_gain_q; /* effective AirPlay x preset-master gain, x1e6 */
} dsp_preset_options_blob_t;

_Static_assert(sizeof(dsp_preset_options_v5_blob_t) != sizeof(dsp_preset_options_v1_blob_t) &&
               sizeof(dsp_preset_options_v5_blob_t) != sizeof(dsp_preset_options_v2_blob_t) &&
               sizeof(dsp_preset_options_v5_blob_t) != sizeof(dsp_preset_options_v3_blob_t),
               "V5 preset options must be distinct from all legacy layouts");
_Static_assert(sizeof(dsp_preset_options_blob_t) != sizeof(dsp_preset_options_v1_blob_t) &&
               sizeof(dsp_preset_options_blob_t) != sizeof(dsp_preset_options_v2_blob_t) &&
               sizeof(dsp_preset_options_blob_t) != sizeof(dsp_preset_options_v3_blob_t) &&
               sizeof(dsp_preset_options_blob_t) != sizeof(dsp_preset_options_v5_blob_t),
               "V6 preset options must be distinct from all previous layouts");

/* V1 used one shared Character record. Retain it as a one-time migration base. */
static dsp_character_t s_legacy_character;
static bool s_legacy_character_valid;

static esp_err_t save_preset_options(dsp_preset_id_t id);

static void begin_audio_config_transition(void)
{
    i2s_output_transition_begin();
}

static void end_audio_config_transition(void)
{
    i2s_output_transition_end();
}

static void apply_legacy_character(void)
{
    dsp_character_t factory = { .mode = DSP_CHARACTER_CUSTOM };
    dsp_character_t migrated = s_legacy_character_valid
        ? s_legacy_character : factory;
    /* air_pct is reserved in the older layouts; HF Presence defaults OFF on migration. */
    migrated.air_pct = 0.0f;

    if (dsp_engine_set_character(&migrated) != ESP_OK)
        ESP_LOGW(TAG, "Could not apply legacy/factory Character fallback");
}

static void apply_default_preset_options(void)
{
    apply_legacy_character();
    (void)dsp_engine_set_character_hf(false, false, 0U, 0U);
    (void)dsp_engine_set_character_hf_v2(&DSP_HF_V2_DEFAULTS);
    (void)dsp_engine_set_dynamic_loudness(false);
    (void)dsp_engine_set_dynamic_bass_max_db(4U);
    (void)dsp_engine_set_dynamic_loudness_calibration(0U, 0.5f);
    (void)dsp_engine_set_character_diagnostics(
        DSP_CHARACTER_STAGE_MASK_ALL, DSP_CHARACTER_FEATURE_MASK_ALL);

    if (g_stereo_ctx) {
        const stereo_spatial_config_t cfg = {
            .mode = STEREO_SPATIAL_MODE_OFF,
            .enable_width_eq = false,
            .enable_decorrelator = false
        };
        stereo_spatial_set_config(g_stereo_ctx, &cfg);
    }
}

static bool preset_options_v1_valid(const dsp_preset_options_v1_blob_t *blob)
{
    return blob &&
        blob->magic == DSP_OPTIONS_MAGIC &&
        blob->version == 1U &&
        blob->hf_a_enabled <= 1U &&
        blob->hf_b_enabled <= 1U &&
        blob->dynamic_loudness_enabled <= 1U &&
        blob->spatial_mode <= STEREO_SPATIAL_MODE_WIDE &&
        blob->enable_width_eq <= 1U &&
        blob->enable_decorrelator <= 1U &&
        blob->hf_a_strength_pct <= 100U &&
        blob->hf_b_strength_pct <= 100U;
}

static esp_err_t apply_legacy_preset_options(
    dsp_preset_id_t id,
    const dsp_preset_options_v1_blob_t *old)
{
    if (!preset_options_v1_valid(old)) {
        ESP_LOGW(TAG, "Preset %d legacy options invalid; using defaults", (int)id);
        apply_default_preset_options();
        return load_character_v8_options(id);
    }

    apply_legacy_character();

    esp_err_t err = dsp_engine_set_character_hf(
        old->hf_a_enabled != 0U, old->hf_b_enabled != 0U,
        old->hf_a_strength_pct, old->hf_b_strength_pct);
    if (err != ESP_OK)
        return err;

    err = dsp_engine_set_dynamic_loudness(
        old->dynamic_loudness_enabled != 0U);
    if (err != ESP_OK)
        return err;

    err = dsp_engine_set_dynamic_bass_max_db(4U);
    if (err != ESP_OK)
        return err;
    err = dsp_engine_set_dynamic_loudness_calibration(0U, 0.5f);
    if (err != ESP_OK)
        return err;

    (void)dsp_engine_set_character_diagnostics(
        DSP_CHARACTER_STAGE_MASK_ALL, DSP_CHARACTER_FEATURE_MASK_ALL);

    if (g_stereo_ctx) {
        const stereo_spatial_config_t cfg = {
            .mode = (stereo_spatial_mode_t)old->spatial_mode,
            .enable_width_eq = old->enable_width_eq != 0U,
            .enable_decorrelator = old->enable_decorrelator != 0U
        };
        stereo_spatial_set_config(g_stereo_ctx, &cfg);
    }

    ESP_LOGI(TAG, "Preset %d V1 options migrated to complete per-preset settings",
             (int)id);
    err = load_character_v8_options(id);
    if (err != ESP_OK)
        return err;
    err = save_preset_options(id);
    if (err != ESP_OK)
        ESP_LOGW(TAG, "Preset %d V1 migration save failed: %s",
                 (int)id, esp_err_to_name(err));
    return ESP_OK;
}

static bool preset_options_v2_valid(const dsp_preset_options_v2_blob_t *blob)
{
    return blob &&
        blob->magic == DSP_OPTIONS_MAGIC &&
        blob->version == 2U &&
        blob->hf_a_enabled <= 1U &&
        blob->hf_b_enabled <= 1U &&
        blob->hf_a_strength_pct <= 100U &&
        blob->hf_b_strength_pct <= 100U &&
        blob->dynamic_loudness_enabled <= 1U &&
        blob->spatial_mode <= STEREO_SPATIAL_MODE_WIDE &&
        blob->enable_width_eq <= 1U &&
        blob->enable_decorrelator <= 1U &&
        (blob->character_stage_mask & (uint8_t)~DSP_CHARACTER_STAGE_MASK_ALL) == 0U &&
        (blob->character_feature_mask & (uint8_t)~DSP_CHARACTER_FEATURE_MASK_ALL) == 0U;
}

static esp_err_t apply_v2_preset_options(
    dsp_preset_id_t id,
    const dsp_preset_options_v2_blob_t *old)
{
    if (!preset_options_v2_valid(old)) {
        ESP_LOGW(TAG, "Preset %d V2 options invalid; using defaults", (int)id);
        apply_default_preset_options();
        return load_character_v8_options(id);
    }

    dsp_character_t migrated_character = old->character;
    migrated_character.air_pct = 0.0f; /* Legacy V4 field; HF Presence starts OFF. */
    esp_err_t err = dsp_engine_set_character(&migrated_character);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Preset %d V2 Character invalid; using defaults", (int)id);
        apply_default_preset_options();
        return load_character_v8_options(id);
    }

    err = dsp_engine_set_character_hf(
        old->hf_a_enabled != 0U, old->hf_b_enabled != 0U,
        old->hf_a_strength_pct, old->hf_b_strength_pct);
    if (err != ESP_OK)
        return err;

    err = dsp_engine_set_dynamic_loudness(old->dynamic_loudness_enabled != 0U);
    if (err != ESP_OK)
        return err;

    err = dsp_engine_set_dynamic_bass_max_db(4U);
    if (err != ESP_OK)
        return err;
    err = dsp_engine_set_dynamic_loudness_calibration(0U, 0.5f);
    if (err != ESP_OK)
        return err;

    /* Firmware upgrade clears any diagnostic bypass left by old A/B tests. */
    err = dsp_engine_set_character_diagnostics(
        DSP_CHARACTER_STAGE_MASK_ALL, DSP_CHARACTER_FEATURE_MASK_ALL);
    if (err != ESP_OK)
        return err;

    if (g_stereo_ctx) {
        const stereo_spatial_config_t cfg = {
            .mode = (stereo_spatial_mode_t)old->spatial_mode,
            .enable_width_eq = old->enable_width_eq != 0U,
            .enable_decorrelator = old->enable_decorrelator != 0U
        };
        stereo_spatial_set_config(g_stereo_ctx, &cfg);
    }

    ESP_LOGI(TAG, "Preset %d V2 options migrated to V6 complete snapshot", (int)id);
    err = load_character_v8_options(id);
    if (err != ESP_OK)
        return err;
    err = save_preset_options(id);
    if (err != ESP_OK)
        ESP_LOGW(TAG, "Preset %d V2 migration save failed: %s",
                 (int)id, esp_err_to_name(err));
    return ESP_OK;
}

static bool preset_options_v3_valid(const dsp_preset_options_v3_blob_t *blob)
{
    return blob &&
        blob->magic == DSP_OPTIONS_MAGIC &&
        (blob->version == 3U || blob->version == 4U) &&
        blob->dsp_enabled <= 1U &&
        blob->hf_a_enabled <= 1U &&
        blob->hf_b_enabled <= 1U &&
        blob->hf_a_strength_pct <= 100U &&
        blob->hf_b_strength_pct <= 100U &&
        blob->dynamic_loudness_enabled <= 1U &&
        blob->spatial_mode <= STEREO_SPATIAL_MODE_WIDE &&
        blob->enable_width_eq <= 1U &&
        blob->enable_decorrelator <= 1U &&
        (blob->version == 3U ||
         (((blob->character_stage_mask & (uint8_t)~DSP_CHARACTER_STAGE_MASK_ALL) == 0U) &&
          ((blob->character_feature_mask & (uint8_t)~DSP_CHARACTER_FEATURE_MASK_ALL) == 0U)));
}

static esp_err_t apply_v3_preset_options(
    dsp_preset_id_t id,
    const dsp_preset_options_v3_blob_t *old)
{
    if (!preset_options_v3_valid(old)) {
        ESP_LOGW(TAG, "Preset %d V3 options invalid; using defaults", (int)id);
        apply_default_preset_options();
        return load_character_v8_options(id);
    }

    dsp_character_t migrated_character = old->character;
    migrated_character.air_pct = 0.0f; /* Prevent an old reserved field becoming HF Presence. */
    esp_err_t err = dsp_engine_set_character(&migrated_character);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Preset %d V3 Character invalid; using defaults", (int)id);
        apply_default_preset_options();
        return load_character_v8_options(id);
    }

    err = dsp_engine_set_character_hf(
        old->hf_a_enabled != 0U, old->hf_b_enabled != 0U,
        old->hf_a_strength_pct, old->hf_b_strength_pct);
    if (err != ESP_OK)
        return err;

    err = dsp_engine_set_dynamic_loudness(
        old->dynamic_loudness_enabled != 0U);
    if (err != ESP_OK)
        return err;

    err = dsp_engine_set_dynamic_bass_max_db(4U);
    if (err != ESP_OK)
        return err;
    err = dsp_engine_set_dynamic_loudness_calibration(0U, 0.5f);
    if (err != ESP_OK)
        return err;

    /* V3 had no active A/B mask; V4 already persisted both masks. */
    const uint8_t stage_mask = (old->version == 3U)
        ? DSP_CHARACTER_STAGE_MASK_ALL : old->character_stage_mask;
    const uint8_t feature_mask = (old->version == 3U)
        ? DSP_CHARACTER_FEATURE_MASK_ALL : old->character_feature_mask;
    err = dsp_engine_set_character_diagnostics(stage_mask, feature_mask);
    if (err != ESP_OK)
        return err;

    if (g_stereo_ctx) {
        const stereo_spatial_config_t cfg = {
            .mode = (stereo_spatial_mode_t)old->spatial_mode,
            .enable_width_eq = old->enable_width_eq != 0U,
            .enable_decorrelator = old->enable_decorrelator != 0U
        };
        stereo_spatial_set_config(g_stereo_ctx, &cfg);
    }

    if (dsp_engine_get_enabled() != (old->dsp_enabled != 0U)) {
        err = dsp_engine_set_enabled(old->dsp_enabled != 0U);
        if (err != ESP_OK)
            return err;
    }

    ESP_LOGW(TAG, "Preset %d V%u -> V6 options migration",
             (int)id, old->version);
    err = load_character_v8_options(id);
    if (err != ESP_OK)
        return err;
    err = save_preset_options(id);
    if (err != ESP_OK)
        ESP_LOGW(TAG, "Preset %d V5 migration save failed: %s",
                 (int)id, esp_err_to_name(err));
    return ESP_OK;
}


static bool preset_options_v5_valid(const dsp_preset_options_v5_blob_t *blob)
{
    return blob &&
        blob->magic == DSP_OPTIONS_MAGIC &&
        blob->version == 5U &&
        blob->dsp_enabled <= 1U &&
        blob->hf_a_enabled <= 1U &&
        blob->hf_b_enabled <= 1U &&
        blob->hf_a_strength_pct <= 100U &&
        blob->hf_b_strength_pct <= 100U &&
        blob->dynamic_loudness_enabled <= 1U &&
        blob->dynamic_bass_max_db <= 5U &&
        blob->spatial_mode <= STEREO_SPATIAL_MODE_WIDE &&
        blob->enable_width_eq <= 1U &&
        blob->enable_decorrelator <= 1U &&
        (blob->character_stage_mask & (uint8_t)~DSP_CHARACTER_STAGE_MASK_ALL) == 0U &&
        (blob->character_feature_mask & (uint8_t)~DSP_CHARACTER_FEATURE_MASK_ALL) == 0U;
}

static esp_err_t apply_v5_preset_options(
    dsp_preset_id_t id,
    const dsp_preset_options_v5_blob_t *old)
{
    if (!preset_options_v5_valid(old)) {
        ESP_LOGW(TAG, "Preset %d V5 options invalid; using defaults", (int)id);
        apply_default_preset_options();
        return load_character_v8_options(id);
    }

    dsp_character_t migrated_character = old->character;
    migrated_character.air_pct = 0.0f; /* V5 did not have the HF Presence control. */
    esp_err_t err = dsp_engine_set_character(&migrated_character);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Preset %d V5 Character invalid; using defaults", (int)id);
        apply_default_preset_options();
        return load_character_v8_options(id);
    }

    err = dsp_engine_set_character_hf(
        old->hf_a_enabled != 0U, old->hf_b_enabled != 0U,
        old->hf_a_strength_pct, old->hf_b_strength_pct);
    if (err != ESP_OK)
        return err;

    err = dsp_engine_set_dynamic_loudness(old->dynamic_loudness_enabled != 0U);
    if (err != ESP_OK)
        return err;
    err = dsp_engine_set_dynamic_bass_max_db(old->dynamic_bass_max_db);
    if (err != ESP_OK)
        return err;

    /* V5 had no SPL calibration; retain its adaptive shape with an estimated 60-phon anchor. */
    err = dsp_engine_set_dynamic_loudness_calibration(0U, 0.5f);
    if (err != ESP_OK)
        return err;

    err = dsp_engine_set_character_diagnostics(
        old->character_stage_mask, old->character_feature_mask);
    if (err != ESP_OK)
        return err;

    if (g_stereo_ctx) {
        const stereo_spatial_config_t cfg = {
            .mode = (stereo_spatial_mode_t)old->spatial_mode,
            .enable_width_eq = old->enable_width_eq != 0U,
            .enable_decorrelator = old->enable_decorrelator != 0U
        };
        stereo_spatial_set_config(g_stereo_ctx, &cfg);
    }

    if (dsp_engine_get_enabled() != (old->dsp_enabled != 0U)) {
        err = dsp_engine_set_enabled(old->dsp_enabled != 0U);
        if (err != ESP_OK)
            return err;
    }

    ESP_LOGW(TAG, "Preset %d V5 -> V6 migration: SPL calibration not yet set",
             (int)id);
    err = load_character_v8_options(id);
    if (err != ESP_OK)
        return err;
    err = save_preset_options(id);
    if (err != ESP_OK)
        ESP_LOGW(TAG, "Preset %d V6 migration save failed: %s",
                 (int)id, esp_err_to_name(err));
    return ESP_OK;
}

static esp_err_t apply_preset_options(dsp_preset_id_t id)
{
    if (id < 0 || id >= DSP_NUM_PRESETS)
        return ESP_ERR_INVALID_ARG;

    (void)dsp_engine_set_character_hf_v2(&DSP_HF_V2_DEFAULTS);
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(DSP_OPTIONS_NS, NVS_READONLY, &nvs);
    if (err != ESP_OK) {
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            apply_default_preset_options();
            return load_character_v8_options(id);
        }
        return err;
    }

    char key[8];
    snprintf(key, sizeof(key), "o%d", (int)id);

    size_t len = 0U;
    err = nvs_get_blob(nvs, key, NULL, &len);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(nvs);
        apply_default_preset_options();
        return load_character_v8_options(id);
    }
    if (err != ESP_OK) {
        nvs_close(nvs);
        return err;
    }

    if (len == sizeof(dsp_preset_options_v1_blob_t)) {
        dsp_preset_options_v1_blob_t old;
        size_t read_len = sizeof(old);
        err = nvs_get_blob(nvs, key, &old, &read_len);
        nvs_close(nvs);
        if (err != ESP_OK || read_len != sizeof(old)) {
            apply_default_preset_options();
            return load_character_v8_options(id);
        }
        return apply_legacy_preset_options(id, &old);
    }

    if (len == sizeof(dsp_preset_options_v2_blob_t)) {
        dsp_preset_options_v2_blob_t old;
        size_t read_len = sizeof(old);
        err = nvs_get_blob(nvs, key, &old, &read_len);
        nvs_close(nvs);
        if (err != ESP_OK || read_len != sizeof(old)) {
            apply_default_preset_options();
            return load_character_v8_options(id);
        }
        return apply_v2_preset_options(id, &old);
    }

    if (len == sizeof(dsp_preset_options_v3_blob_t)) {
        /* V3 and V4 share the same frozen binary layout. */
        dsp_preset_options_v3_blob_t old;
        size_t read_len = sizeof(old);
        err = nvs_get_blob(nvs, key, &old, &read_len);
        nvs_close(nvs);
        if (err != ESP_OK || read_len != sizeof(old)) {
            apply_default_preset_options();
            return load_character_v8_options(id);
        }
        if (old.magic == DSP_OPTIONS_MAGIC &&
            (old.version == 3U || old.version == 4U))
            return apply_v3_preset_options(id, &old);

        ESP_LOGW(TAG, "Preset %d legacy options version unsupported; using defaults",
                 (int)id);
        apply_default_preset_options();
        return load_character_v8_options(id);
    }

    if (len == sizeof(dsp_preset_options_v5_blob_t)) {
        dsp_preset_options_v5_blob_t old;
        size_t read_len = sizeof(old);
        err = nvs_get_blob(nvs, key, &old, &read_len);
        nvs_close(nvs);
        if (err != ESP_OK || read_len != sizeof(old)) {
            apply_default_preset_options();
            return load_character_v8_options(id);
        }
        return apply_v5_preset_options(id, &old);
    }

    if (len != sizeof(dsp_preset_options_blob_t)) {
        nvs_close(nvs);
        ESP_LOGW(TAG, "Preset %d options size unsupported; using defaults", (int)id);
        apply_default_preset_options();
        return load_character_v8_options(id);
    }

    dsp_preset_options_blob_t blob;
    size_t read_len = sizeof(blob);
    err = nvs_get_blob(nvs, key, &blob, &read_len);
    nvs_close(nvs);
    if (err != ESP_OK || read_len != sizeof(blob)) {
        apply_default_preset_options();
        return load_character_v8_options(id);
    }

    if (blob.magic != DSP_OPTIONS_MAGIC || blob.version != DSP_OPTIONS_VERSION) {
        ESP_LOGW(TAG, "Preset %d options version unsupported; preserved, defaults applied",
                 (int)id);
        apply_default_preset_options();
        return load_character_v8_options(id);
    }

    if (blob.dsp_enabled > 1U ||
        blob.hf_a_enabled > 1U || blob.hf_b_enabled > 1U ||
        blob.hf_a_strength_pct > 100U || blob.hf_b_strength_pct > 100U ||
        blob.dynamic_loudness_enabled > 1U ||
        blob.dynamic_bass_max_db > 5U ||
        (blob.dynamic_reference_spl_db != 0U &&
         (blob.dynamic_reference_spl_db < 35U || blob.dynamic_reference_spl_db > 80U)) ||
        blob.dynamic_reference_gain_q < 1000U ||
        blob.dynamic_reference_gain_q > 2000000U ||
        blob.spatial_mode > STEREO_SPATIAL_MODE_WIDE ||
        blob.enable_width_eq > 1U || blob.enable_decorrelator > 1U ||
        (blob.character_stage_mask & (uint8_t)~DSP_CHARACTER_STAGE_MASK_ALL) != 0U ||
        (blob.character_feature_mask & (uint8_t)~DSP_CHARACTER_FEATURE_MASK_ALL) != 0U) {
        ESP_LOGW(TAG, "Preset %d options invalid; using defaults", (int)id);
        apply_default_preset_options();
        return load_character_v8_options(id);
    }

    if (blob.character_stage_mask != DSP_CHARACTER_STAGE_MASK_ALL ||
        blob.character_feature_mask != DSP_CHARACTER_FEATURE_MASK_ALL) {
        ESP_LOGI(TAG,
                 "Preset %d legacy Character A/B mask ignored; all stages and parameters remain ON",
                 (int)id);
    }

    err = dsp_engine_set_character(&blob.character);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Preset %d Character data invalid; using defaults", (int)id);
        apply_default_preset_options();
        return load_character_v8_options(id);
    }

    err = dsp_engine_set_character_hf(
        blob.hf_a_enabled != 0U, blob.hf_b_enabled != 0U,
        blob.hf_a_strength_pct, blob.hf_b_strength_pct);
    if (err != ESP_OK)
        return err;

    err = dsp_engine_set_dynamic_loudness(
        blob.dynamic_loudness_enabled != 0U);
    if (err != ESP_OK)
        return err;

    err = dsp_engine_set_dynamic_bass_max_db(blob.dynamic_bass_max_db);
    if (err != ESP_OK)
        return err;

    err = dsp_engine_set_dynamic_loudness_calibration(
        blob.dynamic_reference_spl_db,
        (float)blob.dynamic_reference_gain_q * 0.000001f);
    if (err != ESP_OK)
        return err;

    err = dsp_engine_set_character_diagnostics(
        blob.character_stage_mask, blob.character_feature_mask);
    if (err != ESP_OK)
        return err;

    if (g_stereo_ctx) {
        const stereo_spatial_config_t cfg = {
            .mode = (stereo_spatial_mode_t)blob.spatial_mode,
            .enable_width_eq = blob.enable_width_eq != 0U,
            .enable_decorrelator = blob.enable_decorrelator != 0U
        };
        stereo_spatial_set_config(g_stereo_ctx, &cfg);
    }

    if (dsp_engine_get_enabled() != (blob.dsp_enabled != 0U)) {
        err = dsp_engine_set_enabled(blob.dsp_enabled != 0U);
        if (err != ESP_OK)
            return err;
    }

    ESP_LOGI(TAG,
             "Preset %d loaded: DSP=%u Character=%u HF=%u/%u Loudness=%u Spatial=%u A/B=%u/%u",
             (int)id, blob.dsp_enabled, blob.character.enabled ? 1U : 0U,
             blob.hf_a_enabled, blob.hf_b_enabled,
             blob.dynamic_loudness_enabled, blob.spatial_mode,
             blob.character_stage_mask, blob.character_feature_mask);
    err = load_hf_v2_options(id);
    if (err != ESP_OK)
        return err;
    return load_character_v8_options(id);
}

static esp_err_t save_preset_options(dsp_preset_id_t id)
{
    if (id < 0 || id >= DSP_NUM_PRESETS)
        return ESP_ERR_INVALID_ARG;

    dsp_preset_options_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = DSP_OPTIONS_MAGIC;
    blob.version = DSP_OPTIONS_VERSION;
    blob.dsp_enabled = dsp_engine_get_enabled() ? 1U : 0U;

    esp_err_t err = dsp_engine_get_character(&blob.character);
    if (err != ESP_OK)
        return err;

    bool hf_a = false, hf_b = false;
    uint8_t hf_a_strength = 0U, hf_b_strength = 0U;
    err = dsp_engine_get_character_hf(
        &hf_a, &hf_b, &hf_a_strength, &hf_b_strength);
    if (err != ESP_OK)
        return err;

    blob.hf_a_enabled = hf_a ? 1U : 0U;
    blob.hf_b_enabled = hf_b ? 1U : 0U;
    blob.hf_a_strength_pct = hf_a_strength;
    blob.hf_b_strength_pct = hf_b_strength;
    blob.dynamic_loudness_enabled =
        dsp_engine_get_dynamic_loudness() ? 1U : 0U;
    blob.dynamic_bass_max_db = dsp_engine_get_dynamic_bass_max_db();
    float dynamic_reference_gain = 0.5f;
    uint8_t dynamic_reference_spl = 0U;
    dsp_engine_get_dynamic_loudness_calibration(
        &dynamic_reference_spl, &dynamic_reference_gain);
    blob.dynamic_reference_spl_db = dynamic_reference_spl;
    blob.dynamic_reference_gain_q =
        (uint32_t)(dynamic_reference_gain * 1000000.0f + 0.5f);

    err = dsp_engine_get_character_diagnostic_masks(
        &blob.character_stage_mask, &blob.character_feature_mask);
    if (err != ESP_OK)
        return err;

    if (g_stereo_ctx) {
        stereo_spatial_config_t cfg;
        stereo_spatial_get_config(g_stereo_ctx, &cfg);
        blob.spatial_mode = (uint8_t)cfg.mode;
        blob.enable_width_eq = cfg.enable_width_eq ? 1U : 0U;
        blob.enable_decorrelator = cfg.enable_decorrelator ? 1U : 0U;
    }

    nvs_handle_t nvs;
    err = nvs_open(DSP_OPTIONS_NS, NVS_READWRITE, &nvs);
    if (err != ESP_OK)
        return err;

    char key[8];
    snprintf(key, sizeof(key), "o%d", (int)id);
    err = nvs_set_blob(nvs, key, &blob, sizeof(blob));
    if (err == ESP_OK)
        err = nvs_commit(nvs);
    nvs_close(nvs);

    if (err == ESP_OK) {
        err = save_hf_v2_options(id);
    }
    if (err == ESP_OK) {
        err = save_character_v8_options(id);
    }
    if (err == ESP_OK) {
        err = save_character_density_options(id);
    }
    if (err == ESP_OK) {
        ESP_LOGI(TAG,
                 "Preset %d saved: DSP=%u Character=%u HF=%u/%u Loudness=%u Spatial=%u A/B=%u/%u",
                 (int)id, blob.dsp_enabled, blob.character.enabled ? 1U : 0U,
                 blob.hf_a_enabled, blob.hf_b_enabled,
                 blob.dynamic_loudness_enabled, blob.spatial_mode,
                 blob.character_stage_mask, blob.character_feature_mask);
    }
    return err;
}

/* Character profiles are independent of PEQ preset snapshots. Every
 * profile keeps its own Character/HF/V8/Sub Bass/Spatial state in NVS. */
static const char *character_profile_key(dsp_character_mode_t mode)
{
    if (mode == DSP_CHARACTER_NEARFIELD) return "char_near";
    if (mode == DSP_CHARACTER_ROOM) return "char_room";
    return NULL;
}

static bool character_profile_blob_valid(
    const dsp_character_profile_blob_t *blob,
    dsp_character_mode_t expected_mode)
{
    if (!blob ||
        blob->magic != DSP_CHARACTER_PROFILE_MAGIC ||
        blob->version != DSP_CHARACTER_PROFILE_VERSION ||
        blob->mode != (uint8_t)expected_mode ||
        blob->character.mode != expected_mode ||
        blob->hf_a_enabled > 1U || blob->hf_b_enabled > 1U ||
        blob->hf_a_strength_pct > 100U || blob->hf_b_strength_pct > 100U ||
        blob->dynamic_loudness_enabled > 1U ||
        blob->dynamic_bass_max_db > 5U ||
        blob->spatial_mode > STEREO_SPATIAL_MODE_WIDE ||
        blob->enable_width_eq > 1U || blob->enable_decorrelator > 1U ||
        blob->v8.p1_strength_pct > 100U ||
        blob->v8.p2_strength_pct > 100U ||
        blob->v8.p3_budget_pct < 5U || blob->v8.p3_budget_pct > 80U ||
        blob->v8.p3_max_reduction_pct > 50U ||
        blob->p3_meter_enabled > 1U ||
        (blob->dynamic_reference_spl_db != 0U &&
         (blob->dynamic_reference_spl_db < 35U ||
          blob->dynamic_reference_spl_db > 80U)) ||
        blob->dynamic_reference_gain_q < 1000U ||
        blob->dynamic_reference_gain_q > 2000000U)
        return false;

    const dsp_character_t *ch = &blob->character;
    const float values[] = {
        ch->warmth_pct, ch->detail_pct, ch->drive_pct,
        ch->softness_pct, ch->air_pct, ch->memory_pct, ch->spectral_pct,
        ch->harmonic_interaction_pct, ch->dynamic_saturation_pct
    };
    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i) {
        if (!isfinite(values[i]) || values[i] < 0.0f || values[i] > 100.0f)
            return false;
    }
    return true;
}

static esp_err_t load_character_profile(
    dsp_character_mode_t mode,
    dsp_character_profile_blob_t *blob)
{
    const char *key = character_profile_key(mode);
    if (!key || !blob)
        return ESP_ERR_INVALID_ARG;

    nvs_handle_t nvs;
    esp_err_t err = nvs_open(DSP_OPTIONS_NS, NVS_READONLY, &nvs);
    if (err != ESP_OK)
        return err;

    size_t len = 0U;
    err = nvs_get_blob(nvs, key, NULL, &len);
    if (err == ESP_OK && len != sizeof(*blob))
        err = ESP_ERR_INVALID_SIZE;
    if (err == ESP_OK) {
        size_t read_len = sizeof(*blob);
        err = nvs_get_blob(nvs, key, blob, &read_len);
        if (err == ESP_OK && read_len != sizeof(*blob))
            err = ESP_ERR_INVALID_SIZE;
    }
    nvs_close(nvs);

    if (err != ESP_OK)
        return err;
    return character_profile_blob_valid(blob, mode)
        ? ESP_OK : ESP_ERR_INVALID_STATE;
}

static esp_err_t save_character_profile(dsp_character_mode_t mode)
{
    const char *key = character_profile_key(mode);
    if (!key)
        return ESP_ERR_INVALID_ARG;

    dsp_character_profile_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = DSP_CHARACTER_PROFILE_MAGIC;
    blob.version = DSP_CHARACTER_PROFILE_VERSION;
    blob.mode = (uint8_t)mode;

    esp_err_t err = dsp_engine_get_character(&blob.character);
    if (err != ESP_OK)
        return err;
    if (blob.character.mode != mode)
        return ESP_ERR_INVALID_STATE;

    bool hf_a = false, hf_b = false;
    err = dsp_engine_get_character_hf(
        &hf_a, &hf_b, &blob.hf_a_strength_pct, &blob.hf_b_strength_pct);
    if (err != ESP_OK) return err;
    blob.hf_a_enabled = hf_a ? 1U : 0U;
    blob.hf_b_enabled = hf_b ? 1U : 0U;

    err = dsp_engine_get_character_hf_v2(&blob.hf_v2);
    if (err != ESP_OK) return err;

    blob.dynamic_loudness_enabled =
        dsp_engine_get_dynamic_loudness() ? 1U : 0U;
    blob.dynamic_bass_max_db = dsp_engine_get_dynamic_bass_max_db();

    if (g_stereo_ctx) {
        stereo_spatial_config_t spatial;
        stereo_spatial_get_config(g_stereo_ctx, &spatial);
        blob.spatial_mode = (uint8_t)spatial.mode;
        blob.enable_width_eq = spatial.enable_width_eq ? 1U : 0U;
        blob.enable_decorrelator = spatial.enable_decorrelator ? 1U : 0U;
    } else {
        blob.spatial_mode = (mode == DSP_CHARACTER_ROOM)
            ? STEREO_SPATIAL_MODE_NATURAL : STEREO_SPATIAL_MODE_OFF;
        blob.enable_width_eq = (mode == DSP_CHARACTER_ROOM) ? 1U : 0U;
        blob.enable_decorrelator = 0U;
    }

    err = dsp_engine_get_character_v8_config(&blob.v8);
    if (err != ESP_OK) return err;

    dsp_character_v8_p3_metrics_t p3_metrics;
    err = dsp_engine_get_character_v8_p3_metrics(&p3_metrics);
    if (err != ESP_OK) return err;
    blob.p3_meter_enabled = p3_metrics.enabled ? 1U : 0U;

    float reference_gain = 0.5f;
    dsp_engine_get_dynamic_loudness_calibration(
        &blob.dynamic_reference_spl_db, &reference_gain);
    blob.dynamic_reference_gain_q =
        (uint32_t)(reference_gain * 1000000.0f + 0.5f);

    if (!character_profile_blob_valid(&blob, mode))
        return ESP_ERR_INVALID_ARG;

    nvs_handle_t nvs;
    err = nvs_open(DSP_OPTIONS_NS, NVS_READWRITE, &nvs);
    if (err != ESP_OK)
        return err;
    err = nvs_set_blob(nvs, key, &blob, sizeof(blob));
    if (err == ESP_OK)
        err = nvs_commit(nvs);
    nvs_close(nvs);

    if (err == ESP_OK)
        ESP_LOGI(TAG, "Character profile %s saved independently",
                 mode == DSP_CHARACTER_NEARFIELD ? "Nearfield" : "Room");
    return err;
}

static esp_err_t save_active_character_mode(dsp_character_mode_t mode)
{
    if (mode != DSP_CHARACTER_CUSTOM &&
        mode != DSP_CHARACTER_NEARFIELD &&
        mode != DSP_CHARACTER_ROOM)
        return ESP_ERR_INVALID_ARG;

    nvs_handle_t nvs;
    esp_err_t err = nvs_open(DSP_OPTIONS_NS, NVS_READWRITE, &nvs);
    if (err != ESP_OK)
        return err;
    err = nvs_set_u8(nvs, "char_active", (uint8_t)mode);
    if (err == ESP_OK)
        err = nvs_commit(nvs);
    nvs_close(nvs);
    return err;
}

static esp_err_t load_active_character_mode(dsp_character_mode_t *mode)
{
    if (!mode)
        return ESP_ERR_INVALID_ARG;

    nvs_handle_t nvs;
    esp_err_t err = nvs_open(DSP_OPTIONS_NS, NVS_READONLY, &nvs);
    if (err != ESP_OK)
        return err;

    uint8_t stored = (uint8_t)DSP_CHARACTER_CUSTOM;
    err = nvs_get_u8(nvs, "char_active", &stored);
    nvs_close(nvs);
    if (err != ESP_OK)
        return err;

    if (stored > DSP_CHARACTER_ROOM)
        return ESP_ERR_INVALID_STATE;
    *mode = (dsp_character_mode_t)stored;
    return ESP_OK;
}

static esp_err_t save_active_character_profile(void)
{
    dsp_character_t character;
    esp_err_t err = dsp_engine_get_character(&character);
    if (err != ESP_OK)
        return err;
    if (character.mode == DSP_CHARACTER_CUSTOM)
        return save_active_character_mode(DSP_CHARACTER_CUSTOM);
    if (character.mode != DSP_CHARACTER_NEARFIELD &&
        character.mode != DSP_CHARACTER_ROOM)
        return ESP_ERR_INVALID_STATE;

    err = save_character_profile(character.mode);
    if (err == ESP_OK)
        err = save_active_character_mode(character.mode);
    return err;
}

static void character_profile_save_worker(void *arg)
{
    (void)arg;
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        /* Coalesce slider drags and rapid switch changes into one NVS commit
         * after the controls have been quiet for the debounce interval. */
        while (ulTaskNotifyTake(
                   pdTRUE,
                   pdMS_TO_TICKS(CHARACTER_PROFILE_SAVE_DEBOUNCE_MS)) > 0U) {
        }

        esp_err_t err = save_active_character_profile();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Deferred Character profile save failed: %s",
                     esp_err_to_name(err));
        }
    }
}

static esp_err_t schedule_active_character_profile_save(void)
{
    if (!s_character_profile_save_task)
        return save_active_character_profile();

    xTaskNotifyGive(s_character_profile_save_task);
    return ESP_OK;
}

static esp_err_t apply_character_profile_blob(
    const dsp_character_profile_blob_t *blob)
{
    if (!blob)
        return ESP_ERR_INVALID_ARG;

    esp_err_t err = dsp_engine_set_character(&blob->character);
    if (err != ESP_OK) return err;

    err = dsp_engine_set_character_hf(
        blob->hf_a_enabled != 0U, blob->hf_b_enabled != 0U,
        blob->hf_a_strength_pct, blob->hf_b_strength_pct);
    if (err != ESP_OK) return err;

    err = dsp_engine_set_character_hf_v2(&blob->hf_v2);
    if (err != ESP_OK) return err;

    err = dsp_engine_set_dynamic_loudness(
        blob->dynamic_loudness_enabled != 0U);
    if (err != ESP_OK) return err;

    err = dsp_engine_set_dynamic_bass_max_db(blob->dynamic_bass_max_db);
    if (err != ESP_OK) return err;

    err = dsp_engine_set_dynamic_loudness_calibration(
        blob->dynamic_reference_spl_db,
        (float)blob->dynamic_reference_gain_q * 0.000001f);
    if (err != ESP_OK) return err;

    err = dsp_engine_set_character_v8_config(&blob->v8);
    if (err != ESP_OK) return err;

    err = dsp_engine_set_character_v8_p3_meter(
        blob->p3_meter_enabled != 0U);
    if (err != ESP_OK) return err;

    if (g_stereo_ctx) {
        const stereo_spatial_config_t spatial = {
            .mode = (stereo_spatial_mode_t)blob->spatial_mode,
            .enable_width_eq = blob->enable_width_eq != 0U,
            .enable_decorrelator = blob->enable_decorrelator != 0U
        };
        stereo_spatial_set_config(g_stereo_ctx, &spatial);
    }

    return ESP_OK;
}

/* Restore a stored profile after a preset change/boot. On the first use of
 * an existing profile, seed its independent record from the current config. */
static esp_err_t load_active_character_profile_or_seed(void)
{
    dsp_character_mode_t active_mode = DSP_CHARACTER_CUSTOM;
    esp_err_t err = load_active_character_mode(&active_mode);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        /* Migrate older firmware: infer the active profile from the preset's
         * Character mode only when no independent selection has been saved. */
        dsp_character_t legacy_character;
        err = dsp_engine_get_character(&legacy_character);
        if (err != ESP_OK)
            return err;
        active_mode = legacy_character.mode;
        if (active_mode == DSP_CHARACTER_CUSTOM)
            return ESP_OK;
        if (active_mode != DSP_CHARACTER_NEARFIELD &&
            active_mode != DSP_CHARACTER_ROOM)
            return ESP_OK;
    } else if (err != ESP_OK) {
        ESP_LOGW(TAG, "Cannot read active Character profile selection: %s",
                 esp_err_to_name(err));
        return ESP_OK;
    }

    if (active_mode == DSP_CHARACTER_CUSTOM) {
        /* Custom is an explicit persistent selection, even if the newly
         * selected PEQ preset contains a legacy Nearfield/Room mode. */
        dsp_character_t current;
        err = dsp_engine_get_character(&current);
        if (err != ESP_OK)
            return err;
        if (current.mode != DSP_CHARACTER_CUSTOM) {
            current.mode = DSP_CHARACTER_CUSTOM;
            return dsp_engine_set_character(&current);
        }
        return ESP_OK;
    }

    dsp_character_profile_blob_t blob;
    err = load_character_profile(active_mode, &blob);
    if (err == ESP_OK)
        return apply_character_profile_blob(&blob);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        /* This is a one-time migration for pre-profile NVS state. */
        dsp_character_t current;
        if (dsp_engine_get_character(&current) == ESP_OK &&
            current.mode == active_mode) {
            esp_err_t save_err = save_character_profile(active_mode);
            if (save_err == ESP_OK)
                save_err = save_active_character_mode(active_mode);
            if (save_err != ESP_OK)
                ESP_LOGW(TAG, "Could not seed Character profile snapshot: %s",
                         esp_err_to_name(save_err));
        } else {
            ESP_LOGW(TAG, "Active Character profile %u has no snapshot; retaining current preset Character",
                     (unsigned)active_mode);
        }
        return ESP_OK;
    }

    ESP_LOGW(TAG, "Character profile snapshot invalid/unreadable; preserving it and keeping preset state in RAM (%s)",
             esp_err_to_name(err));
    return ESP_OK;
}

static esp_err_t reset_preset_options(dsp_preset_id_t id)
{
    if (id < 0 || id >= DSP_NUM_PRESETS)
        return ESP_ERR_INVALID_ARG;

    dsp_preset_options_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = DSP_OPTIONS_MAGIC;
    blob.version = DSP_OPTIONS_VERSION;
    blob.dsp_enabled = 1U;
    blob.character.mode = DSP_CHARACTER_CUSTOM;
    blob.dynamic_bass_max_db = 4U;
    blob.dynamic_reference_spl_db = 0U;
    blob.dynamic_reference_gain_q = 500000U;
    blob.character_stage_mask = DSP_CHARACTER_STAGE_MASK_ALL;
    blob.character_feature_mask = DSP_CHARACTER_FEATURE_MASK_ALL;

    nvs_handle_t nvs;
    esp_err_t err = nvs_open(DSP_OPTIONS_NS, NVS_READWRITE, &nvs);
    if (err != ESP_OK)
        return err;

    char key[8];
    snprintf(key, sizeof(key), "o%d", (int)id);
    err = nvs_set_blob(nvs, key, &blob, sizeof(blob));
    if (err == ESP_OK)
        err = nvs_commit(nvs);
    nvs_close(nvs);

    if (err == ESP_OK)
        err = save_hf_v2_options_for(id, &DSP_HF_V2_DEFAULTS);
    if (err == ESP_OK) {
        dsp_character_v8_config_t v8_defaults;
        character_v8_defaults_for_mode(DSP_CHARACTER_CUSTOM, &v8_defaults);
        err = save_character_v8_options_for(id, &v8_defaults);
    }
    if (err == ESP_OK) {
        const dsp_character_density_t density_defaults = {
            .h2_density_x100 = 400U,
            .h3_density_x100 = 400U
        };
        err = save_character_density_options_for(id, &density_defaults);
    }
    if (err == ESP_OK && id == dsp_engine_get_active_preset())
        err = apply_preset_options(id);
    return err;
}

extern const char web_dsp_html_start[] asm("_binary_web_dsp_html_start");
extern const char web_dsp_html_end[]   asm("_binary_web_dsp_html_end");


// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static esp_err_t read_body(httpd_req_t *req, char *buf, size_t buf_len)
{
    if (req->content_len == 0) {
        buf[0] = '\0';
        return ESP_OK;
    }

    if (req->content_len >= buf_len) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Request too large");
        return ESP_FAIL;
    }

    size_t received = 0;

    while (received < req->content_len) {

        int ret = httpd_req_recv(
            req,
            buf + received,
            req->content_len - received
        );

        if (ret <= 0) {

            if (ret == HTTPD_SOCK_ERR_TIMEOUT)
                httpd_resp_send_408(req);

            return ESP_FAIL;
        }

        received += (size_t)ret;
    }

    buf[received] = '\0';

    return ESP_OK;
}


static cJSON *preset_to_json(dsp_preset_id_t id)
{
    dsp_preset_t p;

    if (dsp_engine_get_preset(id, &p) != ESP_OK)
        return NULL;


    cJSON *o =
        cJSON_CreateObject();

    cJSON_AddNumberToObject(
        o,
        "id",
        (int)id
    );

    cJSON_AddStringToObject(
        o,
        "name",
        p.name
    );

    cJSON_AddNumberToObject(
        o,
        "master_gain_db",
        p.master_gain_db
    );


    cJSON *bands =
        cJSON_CreateArray();


    for (int i = 0; i < p.num_bands; i++) {

        cJSON *b =
            cJSON_CreateObject();

        cJSON_AddNumberToObject(
            b,
            "freq",
            p.bands[i].freq
        );

        cJSON_AddNumberToObject(
            b,
            "gain_db",
            p.bands[i].gain_db
        );

        cJSON_AddNumberToObject(
            b,
            "q",
            p.bands[i].q
        );

        cJSON_AddItemToArray(
            bands,
            b
        );
    }


    cJSON_AddItemToObject(
        o,
        "bands",
        bands
    );


    cJSON *shelf =
        cJSON_CreateObject();

    cJSON_AddNumberToObject(
        shelf,
        "freq",
        p.shelf_freq
    );

    cJSON_AddNumberToObject(
        shelf,
        "gain_db",
        p.shelf_gain_db
    );

    cJSON_AddItemToObject(
        o,
        "shelf",
        shelf
    );


    return o;
}


// ---------------------------------------------------------------------------
// Build complete DSP state
// ---------------------------------------------------------------------------

static cJSON *build_state_json(void)
{
    cJSON *root =
        cJSON_CreateObject();


    // ---------------------------------------------------------
    // Main DSP
    // ---------------------------------------------------------

    cJSON_AddBoolToObject(
        root,
        "enabled",
        dsp_engine_get_enabled()
    );

    cJSON_AddNumberToObject(
        root,
        "active",
        (int)dsp_engine_get_active_preset()
    );

    const dsp_analog_device_model_t analog_model =
        dsp_engine_get_analog_device_model();
    cJSON_AddNumberToObject(root, "analog_device_model", (int)analog_model);
    cJSON_AddStringToObject(root, "analog_device_model_name",
                            dsp_engine_analog_device_model_name(analog_model));
    cJSON_AddBoolToObject(root, "legacy_character_active", false);

    cJSON_AddNumberToObject(
        root,
        "sample_rate",
        44100
    );

    cJSON_AddNumberToObject(root, "airplay_volume",
                            dsp_engine_get_output_volume());
    cJSON_AddBoolToObject(root, "dynamic_loudness_enabled",
                          dsp_engine_get_dynamic_loudness());
    cJSON_AddNumberToObject(root, "dynamic_bass_max_db",
                            dsp_engine_get_dynamic_bass_max_db());


    // ---------------------------------------------------------
    // Stereo Spatial
    // ---------------------------------------------------------

    int spatial_mode = 0;

    bool enable_width_eq = false;
    bool enable_decorrelator = false;


    if (g_stereo_ctx) {

        stereo_spatial_config_t cfg;

        stereo_spatial_get_config(
            g_stereo_ctx,
            &cfg
        );

        spatial_mode =
            (int)cfg.mode;

        enable_width_eq =
            cfg.enable_width_eq;

        enable_decorrelator =
            cfg.enable_decorrelator;
    }


    cJSON_AddNumberToObject(
        root,
        "spatial_mode",
        spatial_mode
    );

    cJSON_AddBoolToObject(
        root,
        "enable_width_eq",
        enable_width_eq
    );

    cJSON_AddBoolToObject(
        root,
        "enable_decorrelator",
        enable_decorrelator
    );


    // ---------------------------------------------------------
    // Analog Character
    // ---------------------------------------------------------

    dsp_character_t character;
    if (dsp_engine_get_character(&character) == ESP_OK) {
        cJSON *ch = cJSON_CreateObject();
        cJSON_AddBoolToObject(ch, "enabled", character.enabled);
        cJSON_AddNumberToObject(ch, "mode", (int)character.mode);
        cJSON_AddNumberToObject(ch, "warmth_pct", character.warmth_pct);
        cJSON_AddNumberToObject(ch, "detail_pct", character.detail_pct);
        cJSON_AddNumberToObject(ch, "drive_pct", character.drive_pct);
        cJSON_AddNumberToObject(ch, "softness_pct", character.softness_pct);
        cJSON_AddNumberToObject(ch, "air_pct", character.air_pct);
        cJSON_AddNumberToObject(ch, "hf_presence_pct", character.air_pct);
        cJSON_AddNumberToObject(ch, "hf_air_pct", character.air_pct); /* legacy alias */
        cJSON_AddNumberToObject(ch, "memory_pct", character.memory_pct);
        cJSON_AddNumberToObject(ch, "spectral_pct", character.spectral_pct);
        cJSON_AddBoolToObject(ch, "harmonic_interaction_enabled",
                              character.harmonic_interaction_enabled);
        cJSON_AddNumberToObject(ch, "harmonic_interaction_pct",
                                character.harmonic_interaction_pct);
        cJSON_AddBoolToObject(ch, "dynamic_saturation_enabled",
                              character.dynamic_saturation_enabled);
        cJSON_AddNumberToObject(ch, "dynamic_saturation_pct",
                                character.dynamic_saturation_pct);
        bool hf_a_enabled = false, hf_b_enabled = false;
        uint8_t hf_a_strength_pct = 0, hf_b_strength_pct = 0;
        (void)dsp_engine_get_character_hf(
            &hf_a_enabled, &hf_b_enabled, &hf_a_strength_pct, &hf_b_strength_pct);
        cJSON_AddBoolToObject(ch, "hf_a_enabled", hf_a_enabled);
        cJSON_AddBoolToObject(ch, "hf_b_enabled", hf_b_enabled);
        cJSON_AddNumberToObject(ch, "hf_a_strength_pct", hf_a_strength_pct);
        cJSON_AddNumberToObject(ch, "hf_b_strength_pct", hf_b_strength_pct);
        dsp_character_hf_v2_t hf_v2;
        if (dsp_engine_get_character_hf_v2(&hf_v2) == ESP_OK) {
            cJSON_AddBoolToObject(ch, "hf_v2_soft_decision_enabled",
                                  hf_v2.soft_decision_enabled);
            cJSON_AddBoolToObject(ch, "hf_v2_stereo_link_enabled",
                                  hf_v2.stereo_link_enabled);
            cJSON_AddBoolToObject(ch, "hf_v2_spectral_flux_enabled",
                                  hf_v2.spectral_flux_enabled);
        }
        cJSON_AddItemToObject(root, "character", ch);
    }


    // ---------------------------------------------------------
    // Presets
    // ---------------------------------------------------------

    cJSON *presets =
        cJSON_CreateArray();


    for (int i = 0;
         i < DSP_NUM_PRESETS;
         i++) {

        cJSON *pj =
            preset_to_json(
                (dsp_preset_id_t)i
            );

        if (pj)
            cJSON_AddItemToArray(
                presets,
                pj
            );
    }


    cJSON_AddItemToObject(
        root,
        "presets",
        presets
    );


    return root;
}


static esp_err_t send_state(httpd_req_t *req)
{
    cJSON *root =
        build_state_json();

    char *text =
        cJSON_PrintUnformatted(root);

    cJSON_Delete(root);


    if (!text) {

        httpd_resp_send_500(req);

        return ESP_FAIL;
    }


    httpd_resp_set_type(
        req,
        "application/json"
    );

    httpd_resp_send(
        req,
        text,
        HTTPD_RESP_USE_STRLEN
    );

    free(text);

    return ESP_OK;
}


static esp_err_t send_error_json(
    httpd_req_t *req,
    int code,
    const char *msg
)
{
    httpd_resp_set_status(
        req,
        code == 400
            ? "400 Bad Request"
            : "500 Internal Server Error"
    );

    httpd_resp_set_type(
        req,
        "application/json"
    );


    char body[128];

    snprintf(
        body,
        sizeof(body),
        "{\"ok\":false,\"error\":\"%s\"}",
        msg
    );


    httpd_resp_send(
        req,
        body,
        HTTPD_RESP_USE_STRLEN
    );


    return ESP_FAIL;
}


static dsp_preset_id_t get_target_preset(
    cJSON *body
)
{
    if (!body)
        return dsp_engine_get_active_preset();


    cJSON *p =
        cJSON_GetObjectItem(
            body,
            "preset"
        );


    if (cJSON_IsNumber(p) &&
        p->valueint >= 0 &&
        p->valueint < DSP_NUM_PRESETS) {

        return (dsp_preset_id_t)
            p->valueint;
    }


    return dsp_engine_get_active_preset();
}


static cJSON *parse_request_json(
    httpd_req_t *req,
    char *buf,
    size_t buf_len
)
{
    if (read_body(req, buf, buf_len) != ESP_OK)
        return NULL;


    if (buf[0] == '\0')
        return NULL;


    return cJSON_Parse(buf);
}


// ---------------------------------------------------------------------------
// Handlers
// ---------------------------------------------------------------------------

static esp_err_t dsp_page_handler(
    httpd_req_t *req
)
{
    httpd_resp_set_type(req, "text/html");

    /* The page is embedded in firmware. Never allow a browser/proxy to keep
     * an older /dsp page after OTA or a firmware rebuild. */
    httpd_resp_set_hdr(req, "Cache-Control",
                       "no-store, no-cache, must-revalidate, max-age=0");
    httpd_resp_set_hdr(req, "Pragma", "no-cache");
    httpd_resp_set_hdr(req, "Expires", "0");

    httpd_resp_send(
        req,
        web_dsp_html_start,
        web_dsp_html_end - web_dsp_html_start
    );

    return ESP_OK;
}


static esp_err_t api_state_handler(
    httpd_req_t *req
)
{
    return send_state(req);
}


// ---------------------------------------------------------------------------
// DSP ENABLE
// ---------------------------------------------------------------------------

static esp_err_t api_enabled_handler(
    httpd_req_t *req
)
{
    char buf[128];

    cJSON *body =
        parse_request_json(
            req,
            buf,
            sizeof(buf)
        );


    if (!body)
        return send_error_json(
            req,
            400,
            "invalid or empty json"
        );


    cJSON *en =
        cJSON_GetObjectItem(
            body,
            "enabled"
        );


    if (!cJSON_IsBool(en)) {

        cJSON_Delete(body);

        return send_error_json(
            req,
            400,
            "missing 'enabled'"
        );
    }


    begin_audio_config_transition();
    esp_err_t set_err = dsp_engine_set_enabled(cJSON_IsTrue(en));
    end_audio_config_transition();

    cJSON_Delete(body);
    if (set_err != ESP_OK)
        return send_error_json(req, 500, "cannot update DSP enabled state");

    return send_state(req);
}


// ---------------------------------------------------------------------------
// Analog Device Model: topology selection + persistent NVS state
// ---------------------------------------------------------------------------

static esp_err_t api_analog_device_model_handler(httpd_req_t *req)
{
    char buf[96];
    cJSON *body = parse_request_json(req, buf, sizeof(buf));
    if (!body)
        return send_error_json(req, 400, "invalid or empty json");

    cJSON *item = cJSON_GetObjectItemCaseSensitive(body, "model");
    if (!cJSON_IsNumber(item) ||
        item->valuedouble != (double)item->valueint ||
        !analog_model_id_supported(item->valueint)) {
        cJSON_Delete(body);
        return send_error_json(req, 400, "invalid analog device model id");
    }

    const dsp_analog_device_model_t model =
        (dsp_analog_device_model_t)item->valueint;
    cJSON_Delete(body);

    /*
     * Persist first so a storage failure cannot leave the runtime mode changed
     * while reboot would restore the previous mode. The engine setter is
     * deterministic for the two IDs validated above.
     */
    const dsp_analog_device_model_t previous_model =
        dsp_engine_get_analog_device_model();
    esp_err_t err = save_analog_device_model(model);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Analog Device Model NVS save failed: %s",
                 esp_err_to_name(err));
        return send_error_json(req, 500,
                               "analog device model not changed; NVS save failed");
    }

    err = dsp_engine_set_analog_device_model(model);
    if (err != ESP_OK) {
        const esp_err_t rollback_err =
            save_analog_device_model(previous_model);
        if (rollback_err != ESP_OK) {
            ESP_LOGE(TAG, "Analog Device Model NVS rollback failed: %s",
                     esp_err_to_name(rollback_err));
        }
        return send_error_json(req, 500, "analog device model activation failed");
    }

    return send_state(req);
}

/* Read-only Program-Adaptive telemetry; no controls or engine mutation. */
static esp_err_t api_analog_device_diag_handler(httpd_req_t *req)
{
    analog_device_model_telemetry_t telemetry;
    analog_device_model_get_telemetry(&telemetry);

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON_AddBoolToObject(
        root, "triode_selected",
        dsp_engine_get_analog_device_model() ==
            DSP_ANALOG_DEVICE_ECC83_TRIODE);
    cJSON_AddNumberToObject(root, "density_pct",
                            (double)telemetry.program_density * 100.0);
    cJSON_AddNumberToObject(root, "transient_pct",
                            (double)telemetry.transient_guard * 100.0);
    cJSON_AddNumberToObject(root, "drive_pct",
                            (double)telemetry.drive_gain * 100.0);
    cJSON_AddBoolToObject(root, "current_lut_internal_sram",
                           telemetry.current_lut_internal_sram);
    cJSON_AddNumberToObject(root, "cycles_avg_per_frame",
                            telemetry.cycles_avg_per_frame);
    cJSON_AddNumberToObject(root, "cycles_max_per_frame",
                            telemetry.cycles_max_per_frame);

    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    const esp_err_t send_err = httpd_resp_send(
        req, json, HTTPD_RESP_USE_STRLEN);
    free(json);
    return send_err;
}


// ---------------------------------------------------------------------------
// Analog Character: profile A/B + realtime controls
// ---------------------------------------------------------------------------

static esp_err_t send_character_diag_state(httpd_req_t *req)
{
    dsp_character_diagnostics_t diag;
    if (dsp_engine_get_character_diagnostics(&diag) != ESP_OK)
        return httpd_resp_send_500(req);

    cJSON *root = cJSON_CreateObject();
    if (!root)
        return httpd_resp_send_500(req);

    cJSON_AddNumberToObject(root, "stage_mask", diag.stage_mask);
    cJSON_AddNumberToObject(root, "feature_mask", diag.feature_mask);
    cJSON_AddNumberToObject(root, "blocks", diag.blocks);
    cJSON_AddNumberToObject(root, "cpu_mhz", diag.cpu_mhz);
    cJSON_AddBoolToObject(root, "timing_enabled", diag.timing_enabled);

    cJSON *avg = cJSON_CreateArray();
    cJSON *max = cJSON_CreateArray();
    if (!avg || !max) {
        cJSON_Delete(avg);
        cJSON_Delete(max);
        cJSON_Delete(root);
        return httpd_resp_send_500(req);
    }

    for (int i = 0; i < 3; ++i) {
        cJSON_AddItemToArray(avg, cJSON_CreateNumber(diag.stage_avg_us[i]));
        cJSON_AddItemToArray(max, cJSON_CreateNumber(diag.stage_max_us[i]));
    }
    cJSON_AddItemToObject(root, "stage_avg_us", avg);
    cJSON_AddItemToObject(root, "stage_max_us", max);

    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json)
        return httpd_resp_send_500(req);

    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    free(json);
    return err;
}

static esp_err_t send_character_v8_p3_state(httpd_req_t *req)
{
    dsp_character_v8_p3_metrics_t metrics;
    if (dsp_engine_get_character_v8_p3_metrics(&metrics) != ESP_OK)
        return httpd_resp_send_500(req);

    cJSON *root = cJSON_CreateObject();
    if (!root)
        return httpd_resp_send_500(req);

    cJSON_AddBoolToObject(root, "enabled", metrics.enabled);
    cJSON_AddNumberToObject(root, "blocks", metrics.blocks);
    cJSON_AddNumberToObject(root, "dry_rms", metrics.dry_rms);
    cJSON_AddNumberToObject(root, "harmonic_rms", metrics.harmonic_rms);
    cJSON_AddNumberToObject(root, "harmonic_to_dry_pct",
                            metrics.harmonic_to_dry_pct);
    cJSON_AddNumberToObject(root, "stage1_harmonic_rms", metrics.stage1_harmonic_rms);
    cJSON_AddNumberToObject(root, "stage1_to_band_pct", metrics.stage1_to_band_pct);
    cJSON_AddNumberToObject(root, "stage2_harmonic_rms", metrics.stage2_harmonic_rms);
    cJSON_AddNumberToObject(root, "stage2_to_band_pct", metrics.stage2_to_band_pct);
    cJSON_AddNumberToObject(root, "hf_air_source_rms", metrics.hf_air_source_rms);
    cJSON_AddNumberToObject(root, "hf_air_harmonic_rms", metrics.hf_air_harmonic_rms);
    cJSON_AddNumberToObject(root, "hf_air_to_band_pct", metrics.hf_air_to_band_pct);
    cJSON_AddNumberToObject(root, "inband_dry_rms", metrics.inband_dry_rms);
    cJSON_AddNumberToObject(root, "inband_harmonic_rms", metrics.inband_harmonic_rms);
    cJSON_AddNumberToObject(root, "inband_harmonic_to_dry_pct",
                            metrics.inband_harmonic_to_dry_pct);
    cJSON_AddNumberToObject(root, "p1_activity_pct", metrics.p1_activity_pct);
    cJSON_AddNumberToObject(root, "p2_activity_pct", metrics.p2_activity_pct);
    cJSON_AddNumberToObject(root, "p12_h2_reduction_pct",
                            metrics.p12_h2_reduction_pct);
    cJSON_AddNumberToObject(root, "p12_h3_reduction_pct",
                            metrics.p12_h3_reduction_pct);
    cJSON_AddNumberToObject(root, "p3_applied_reduction_pct",
                            metrics.p3_applied_reduction_pct);

    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json)
        return httpd_resp_send_500(req);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    free(json);
    return err;
}

static esp_err_t api_character_v8_p3_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET)
        return send_character_v8_p3_state(req);

    char buf[128];
    cJSON *body = parse_request_json(req, buf, sizeof(buf));
    if (!body)
        return send_error_json(req, 400, "invalid or empty json");

    cJSON *enabled = cJSON_GetObjectItem(body, "enabled");
    if (!cJSON_IsBool(enabled)) {
        cJSON_Delete(body);
        return send_error_json(req, 400, "boolean enabled required");
    }

    const bool value = cJSON_IsTrue(enabled);
    cJSON_Delete(body);
    esp_err_t err = dsp_engine_set_character_v8_p3_meter(value);
    if (err != ESP_OK)
        return send_error_json(req, 500, "cannot update V8 P3 meter");
    err = schedule_active_character_profile_save();
    if (err != ESP_OK)
        return send_error_json(req, 500, "cannot persist active Character profile");
    return send_character_v8_p3_state(req);
}

static esp_err_t send_character_v8_state(httpd_req_t *req)
{
    dsp_character_v8_config_t config;
    dsp_character_density_t density;
    dsp_character_v8_p3_metrics_t metrics;
    if (dsp_engine_get_character_v8_config(&config) != ESP_OK ||
        dsp_engine_get_character_density(&density) != ESP_OK ||
        dsp_engine_get_character_v8_p3_metrics(&metrics) != ESP_OK)
        return httpd_resp_send_500(req);

    cJSON *root = cJSON_CreateObject();
    if (!root)
        return httpd_resp_send_500(req);

    cJSON_AddBoolToObject(root, "p1_enabled", config.p1_enabled);
    cJSON_AddNumberToObject(root, "p1_strength_pct", config.p1_strength_pct);
    cJSON_AddBoolToObject(root, "p2_enabled", config.p2_enabled);
    cJSON_AddNumberToObject(root, "p2_strength_pct", config.p2_strength_pct);
    cJSON_AddBoolToObject(root, "p3_enabled", config.p3_enabled);
    cJSON_AddNumberToObject(root, "p3_budget_pct", config.p3_budget_pct);
    cJSON_AddNumberToObject(root, "p3_max_reduction_pct",
                            config.p3_max_reduction_pct);
    cJSON_AddNumberToObject(root, "h2_density_x100", density.h2_density_x100);
    cJSON_AddNumberToObject(root, "h3_density_x100", density.h3_density_x100);
    cJSON_AddBoolToObject(root, "p3_meter_enabled", metrics.enabled);
    cJSON_AddNumberToObject(root, "p3_meter_blocks", metrics.blocks);
    cJSON_AddNumberToObject(root, "dry_rms", metrics.dry_rms);
    cJSON_AddNumberToObject(root, "harmonic_rms", metrics.harmonic_rms);
    cJSON_AddNumberToObject(root, "harmonic_to_dry_pct",
                            metrics.harmonic_to_dry_pct);
    cJSON_AddNumberToObject(root, "stage1_harmonic_rms", metrics.stage1_harmonic_rms);
    cJSON_AddNumberToObject(root, "stage1_to_band_pct", metrics.stage1_to_band_pct);
    cJSON_AddNumberToObject(root, "stage2_harmonic_rms", metrics.stage2_harmonic_rms);
    cJSON_AddNumberToObject(root, "stage2_to_band_pct", metrics.stage2_to_band_pct);
    cJSON_AddNumberToObject(root, "hf_air_source_rms", metrics.hf_air_source_rms);
    cJSON_AddNumberToObject(root, "hf_air_harmonic_rms", metrics.hf_air_harmonic_rms);
    cJSON_AddNumberToObject(root, "hf_air_to_band_pct", metrics.hf_air_to_band_pct);
    cJSON_AddNumberToObject(root, "inband_dry_rms", metrics.inband_dry_rms);
    cJSON_AddNumberToObject(root, "inband_harmonic_rms", metrics.inband_harmonic_rms);
    cJSON_AddNumberToObject(root, "inband_harmonic_to_dry_pct",
                            metrics.inband_harmonic_to_dry_pct);
    cJSON_AddNumberToObject(root, "p1_activity_pct", metrics.p1_activity_pct);
    cJSON_AddNumberToObject(root, "p2_activity_pct", metrics.p2_activity_pct);
    cJSON_AddNumberToObject(root, "p12_h2_reduction_pct",
                            metrics.p12_h2_reduction_pct);
    cJSON_AddNumberToObject(root, "p12_h3_reduction_pct",
                            metrics.p12_h3_reduction_pct);
    cJSON_AddNumberToObject(root, "p3_applied_reduction_pct",
                            metrics.p3_applied_reduction_pct);

    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json)
        return httpd_resp_send_500(req);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    free(json);
    return err;
}

static bool v8_read_optional_bool(cJSON *body, const char *name,
                                  bool *value, bool *changed)
{
    cJSON *item = cJSON_GetObjectItemCaseSensitive(body, name);
    if (!item)
        return true;
    if (!cJSON_IsBool(item))
        return false;
    *value = cJSON_IsTrue(item);
    *changed = true;
    return true;
}

static bool v8_read_optional_pct(cJSON *body, const char *name,
                                 uint8_t *value, uint8_t minimum,
                                 uint8_t maximum, bool *changed)
{
    cJSON *item = cJSON_GetObjectItemCaseSensitive(body, name);
    if (!item)
        return true;
    if (!cJSON_IsNumber(item) || item->valuedouble < (double)minimum ||
        item->valuedouble > (double)maximum ||
        item->valuedouble != (double)item->valueint)
        return false;
    *value = (uint8_t)item->valueint;
    *changed = true;
    return true;
}

static bool v8_read_optional_density(cJSON *body, const char *name,
                                    uint16_t *value, bool *changed)
{
    cJSON *item = cJSON_GetObjectItemCaseSensitive(body, name);
    if (!item)
        return true;
    if (!cJSON_IsNumber(item) || item->valueint != 400 ||
        item->valuedouble != (double)item->valueint)
        return false;
    *value = (uint16_t)item->valueint;
    *changed = true;
    return true;
}

static esp_err_t api_character_v8_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET)
        return send_character_v8_state(req);

    char buf[256];
    cJSON *body = parse_request_json(req, buf, sizeof(buf));
    if (!body)
        return send_error_json(req, 400, "invalid or empty json");

    dsp_character_v8_config_t config;
    dsp_character_density_t density;
    if (dsp_engine_get_character_v8_config(&config) != ESP_OK ||
        dsp_engine_get_character_density(&density) != ESP_OK) {
        cJSON_Delete(body);
        return httpd_resp_send_500(req);
    }
    bool changed = false;
    bool density_changed = false;
    bool meter_changed = false;
    dsp_character_v8_p3_metrics_t metrics;
    if (dsp_engine_get_character_v8_p3_metrics(&metrics) != ESP_OK) {
        cJSON_Delete(body);
        return httpd_resp_send_500(req);
    }
    bool meter_enabled = metrics.enabled;

    const bool valid =
        v8_read_optional_bool(body, "p1_enabled", &config.p1_enabled, &changed) &&
        v8_read_optional_pct(body, "p1_strength_pct", &config.p1_strength_pct,
                             0U, 100U, &changed) &&
        v8_read_optional_bool(body, "p2_enabled", &config.p2_enabled, &changed) &&
        v8_read_optional_pct(body, "p2_strength_pct", &config.p2_strength_pct,
                             0U, 100U, &changed) &&
        v8_read_optional_bool(body, "p3_enabled", &config.p3_enabled, &changed) &&
        v8_read_optional_pct(body, "p3_budget_pct", &config.p3_budget_pct,
                             5U, 80U, &changed) &&
        v8_read_optional_pct(body, "p3_max_reduction_pct",
                             &config.p3_max_reduction_pct, 0U, 50U, &changed) &&
        v8_read_optional_bool(body, "p3_meter_enabled", &meter_enabled,
                              &meter_changed) &&
        v8_read_optional_density(body, "h2_density_x100",
                                 &density.h2_density_x100, &density_changed) &&
        v8_read_optional_density(body, "h3_density_x100",
                                 &density.h3_density_x100, &density_changed);
    cJSON_Delete(body);
    if (!valid)
        return send_error_json(req, 400, "invalid V8 fields or percentage range");
    if (!changed && !density_changed && !meter_changed)
        return send_error_json(req, 400, "at least one V8 setting is required");

    if (changed) {
        esp_err_t err = dsp_engine_set_character_v8_config(&config);
        if (err != ESP_OK)
            return send_error_json(req, 400, "invalid V8 configuration");
    }
    if (density_changed) {
        esp_err_t err = dsp_engine_set_character_density(&density);
        if (err != ESP_OK)
            return send_error_json(req, 400, "invalid Character H2/H3 density multiplier");
    }
    if (meter_changed) {
        esp_err_t err = dsp_engine_set_character_v8_p3_meter(meter_enabled);
        if (err != ESP_OK)
            return send_error_json(req, 500, "cannot update V8 P3 meter");
    }
    esp_err_t profile_err = schedule_active_character_profile_save();
    if (profile_err != ESP_OK)
        return send_error_json(req, 500, "cannot persist active Character profile");
    return send_character_v8_state(req);
}

static esp_err_t api_character_diag_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET)
        return send_character_diag_state(req);

    char buf[128];
    cJSON *body = parse_request_json(req, buf, sizeof(buf));
    if (!body)
        return send_error_json(req, 400, "invalid or empty json");

    cJSON *reset = cJSON_GetObjectItem(body, "reset");
    if (cJSON_IsTrue(reset)) {
        cJSON_Delete(body);
        begin_audio_config_transition();
        esp_err_t reset_err = dsp_engine_set_character_diagnostics(
            DSP_CHARACTER_STAGE_MASK_ALL, DSP_CHARACTER_FEATURE_MASK_ALL);
        end_audio_config_transition();
        if (reset_err == ESP_OK)
            reset_err = save_preset_options(dsp_engine_get_active_preset());
        if (reset_err != ESP_OK)
            return send_error_json(req, 500,
                                   "cannot reset and save Character diagnostic masks");
        ESP_LOGI(TAG, "Character diagnostic masks reset to ALL and saved to active preset");
        return send_character_diag_state(req);
    }

    cJSON *stage = cJSON_GetObjectItem(body, "stage_mask");
    cJSON *feature = cJSON_GetObjectItem(body, "feature_mask");
    cJSON *timing = cJSON_GetObjectItem(body, "timing_enabled");
    const bool masks_changed = (stage != NULL) || (feature != NULL);
    const bool timing_changed = (timing != NULL);

    if (((stage == NULL) != (feature == NULL)) ||
        (masks_changed &&
         (!cJSON_IsNumber(stage) || !cJSON_IsNumber(feature) ||
          stage->valueint < 0 ||
          stage->valueint > (int)DSP_CHARACTER_STAGE_MASK_ALL ||
          feature->valueint < 0 ||
          feature->valueint > (int)DSP_CHARACTER_FEATURE_MASK_ALL)) ||
        (timing_changed && !cJSON_IsBool(timing)) ||
        (!masks_changed && !timing_changed)) {
        cJSON_Delete(body);
        return send_error_json(req, 400,
            "provide valid stage_mask + feature_mask, or timing_enabled boolean, or reset=true");
    }

    begin_audio_config_transition();
    esp_err_t err = ESP_OK;
    if (masks_changed) {
        err = dsp_engine_set_character_diagnostics(
            (uint8_t)stage->valueint, (uint8_t)feature->valueint);
    }
    if (err == ESP_OK && timing_changed) {
        err = dsp_engine_set_character_timing_enabled(cJSON_IsTrue(timing));
    }
    end_audio_config_transition();
    cJSON_Delete(body);

    if (err != ESP_OK)
        return send_error_json(req, 400, "cannot update Character diagnostics");

    return send_character_diag_state(req);
}


/* ============================================================
 * Adaptive Sub Bass handler (legacy NVS fields retained for compatibility)
 * ============================================================ */

static esp_err_t api_loudness_handler(httpd_req_t *req)
{
    char buf[192];
    cJSON *body = parse_request_json(req, buf, sizeof(buf));
    if (!body)
        return send_error_json(req, 400, "invalid or empty json");

    cJSON *enabled = cJSON_GetObjectItem(body, "enabled");
    cJSON *bass_max = cJSON_GetObjectItem(body, "bass_max_db");
    if ((enabled && !cJSON_IsBool(enabled)) ||
        (bass_max && (!cJSON_IsNumber(bass_max) ||
         bass_max->valuedouble < 0.0 || bass_max->valuedouble > 5.0 ||
         (double)bass_max->valueint != bass_max->valuedouble))) {
        cJSON_Delete(body);
        return send_error_json(req, 400, "invalid Adaptive Sub Bass setting");
    }

    const bool has_enabled = enabled != NULL;
    const bool enabled_value = has_enabled && cJSON_IsTrue(enabled);
    const bool has_bass_max = bass_max != NULL;
    const uint8_t bass_max_value = has_bass_max ? (uint8_t)bass_max->valueint : 0U;
    cJSON_Delete(body);

    begin_audio_config_transition();
    esp_err_t err = ESP_OK;
    if (has_enabled)
        err = dsp_engine_set_dynamic_loudness(enabled_value);
    if (err == ESP_OK && has_bass_max)
        err = dsp_engine_set_dynamic_bass_max_db(bass_max_value);
    end_audio_config_transition();

    if (err != ESP_OK)
        return send_error_json(req, 400, "cannot update Adaptive Sub Bass settings");
    err = schedule_active_character_profile_save();
    if (err != ESP_OK)
        return send_error_json(req, 500, "cannot persist active Character profile");
    return send_state(req);
}


/* ============================================================
 * Analog Character handler
 * ============================================================ */

/* Profile values are deliberately conservative: PEQ remains the static tonal
 * foundation; Character adds only a light B&O-style harmonic texture. */
static void character_listening_profile_defaults(
    dsp_character_t *character,
    dsp_character_mode_t mode,
    bool *hf_a_enabled,
    bool *hf_b_enabled,
    uint8_t *hf_a_strength,
    uint8_t *hf_b_strength,
    uint8_t *bass_max_db,
    dsp_character_hf_v2_t *hf_v2)
{
    if (!character || !hf_a_enabled || !hf_b_enabled ||
        !hf_a_strength || !hf_b_strength || !bass_max_db || !hf_v2)
        return;

    character->enabled = true;
    character->mode = mode;
    character->harmonic_interaction_enabled = true;
    character->dynamic_saturation_enabled = true;
    character->dynamic_saturation_pct = (mode == DSP_CHARACTER_NEARFIELD) ? 22.0f : 16.0f;
    character->air_pct = (mode == DSP_CHARACTER_NEARFIELD) ? 6.0f : 3.0f;

    *hf_a_enabled = true;
    *hf_b_enabled = false;
    *hf_b_strength = 0U;
    hf_v2->soft_decision_enabled = true;
    hf_v2->stereo_link_enabled = true;
    hf_v2->spectral_flux_enabled = false;

    if (mode == DSP_CHARACTER_NEARFIELD) {
        character->warmth_pct = 12.0f;
        character->detail_pct = 5.0f;
        character->drive_pct = 6.0f;
        character->harmonic_interaction_pct = 5.0f;
        *hf_a_strength = 10U;
        *bass_max_db = 1U;
    } else {
        character->warmth_pct = 24.0f;
        character->detail_pct = 10.0f;
        character->drive_pct = 6.0f;
        character->harmonic_interaction_pct = 10.0f;
        *hf_a_strength = 25U;
        *bass_max_db = 2U;
    }
}

static esp_err_t character_profile_selection_state(
    dsp_character_mode_t mode,
    dsp_character_t *character,
    bool *hf_a_enabled,
    bool *hf_b_enabled,
    uint8_t *hf_a_strength,
    uint8_t *hf_b_strength,
    uint8_t *bass_max_db,
    dsp_character_hf_v2_t *hf_v2,
    dsp_character_v8_config_t *v8,
    bool *loudness_enabled,
    stereo_spatial_config_t *spatial,
    bool *p3_meter_enabled)
{
    if (!character || !hf_a_enabled || !hf_b_enabled ||
        !hf_a_strength || !hf_b_strength || !bass_max_db || !hf_v2 ||
        !v8 || !loudness_enabled || !spatial || !p3_meter_enabled)
        return ESP_ERR_INVALID_ARG;

    dsp_character_profile_blob_t blob;
    esp_err_t err = load_character_profile(mode, &blob);
    if (err == ESP_OK) {
        *character = blob.character;
        *hf_a_enabled = blob.hf_a_enabled != 0U;
        *hf_b_enabled = blob.hf_b_enabled != 0U;
        *hf_a_strength = blob.hf_a_strength_pct;
        *hf_b_strength = blob.hf_b_strength_pct;
        *bass_max_db = blob.dynamic_bass_max_db;
        *hf_v2 = blob.hf_v2;
        *v8 = blob.v8;
        *loudness_enabled = blob.dynamic_loudness_enabled != 0U;
        spatial->mode = (stereo_spatial_mode_t)blob.spatial_mode;
        spatial->enable_width_eq = blob.enable_width_eq != 0U;
        spatial->enable_decorrelator = blob.enable_decorrelator != 0U;
        *p3_meter_enabled = blob.p3_meter_enabled != 0U;
        return ESP_OK;
    }

    if (err != ESP_ERR_NVS_NOT_FOUND &&
        err != ESP_ERR_INVALID_SIZE &&
        err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    if (err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "Character profile snapshot invalid; rebuilding profile defaults");
    }

    character_listening_profile_defaults(
        character, mode, hf_a_enabled, hf_b_enabled,
        hf_a_strength, hf_b_strength, bass_max_db, hf_v2);
    character_v8_defaults_for_mode(mode, v8);
    *loudness_enabled = true;
    *p3_meter_enabled = false;
    spatial->mode = (mode == DSP_CHARACTER_ROOM)
        ? STEREO_SPATIAL_MODE_NATURAL : STEREO_SPATIAL_MODE_OFF;
    spatial->enable_width_eq = (mode == DSP_CHARACTER_ROOM);
    spatial->enable_decorrelator = false;
    return ESP_OK;
}

static esp_err_t api_character_handler(httpd_req_t *req)
{
    char buf[512];
    cJSON *body = parse_request_json(req, buf, sizeof(buf));
    if (!body)
        return send_error_json(req, 400, "invalid or empty json");

    dsp_character_t current;
    if (dsp_engine_get_character(&current) != ESP_OK) {
        cJSON_Delete(body);
        return send_error_json(req, 500, "cannot read character config");
    }
    const dsp_character_t previous = current;

    bool apply_voicing_profile = false;
    bool v8_profile_selected = false;
    bool voicing_hf_a_enabled = false;
    bool voicing_hf_b_enabled = false;
    uint8_t voicing_hf_a_strength = 0U;
    uint8_t voicing_hf_b_strength = 0U;
    uint8_t voicing_bass_max_db = 1U;
    dsp_character_hf_v2_t voicing_hf_v2 = DSP_HF_V2_DEFAULTS;
    dsp_character_v8_config_t voicing_v8;
    memset(&voicing_v8, 0, sizeof(voicing_v8));
    bool voicing_loudness_enabled = true;
    bool voicing_p3_meter_enabled = false;
    stereo_spatial_config_t voicing_spatial = {
        .mode = STEREO_SPATIAL_MODE_OFF,
        .enable_width_eq = false,
        .enable_decorrelator = false
    };
    esp_err_t err = ESP_OK;

    cJSON *profile = cJSON_GetObjectItem(body, "profile");
    if (profile) {
        if (!cJSON_IsNumber(profile) ||
            (profile->valueint != DSP_CHARACTER_NEARFIELD &&
             profile->valueint != DSP_CHARACTER_ROOM)) {
            cJSON_Delete(body);
            return send_error_json(req, 400,
                "profile must be 1 (Nearfield 60-80 cm) or 2 (Room)");
        }

        if ((current.mode == DSP_CHARACTER_NEARFIELD ||
             current.mode == DSP_CHARACTER_ROOM) &&
            current.mode != (dsp_character_mode_t)profile->valueint) {
            err = save_character_profile(current.mode);
            if (err != ESP_OK) {
                cJSON_Delete(body);
                return send_error_json(req, 500, "cannot save previous Character profile");
            }
        }
        apply_voicing_profile = true;
        v8_profile_selected = true;
        err = character_profile_selection_state(
            (dsp_character_mode_t)profile->valueint,
            &current, &voicing_hf_a_enabled, &voicing_hf_b_enabled,
            &voicing_hf_a_strength, &voicing_hf_b_strength,
            &voicing_bass_max_db, &voicing_hf_v2, &voicing_v8,
            &voicing_loudness_enabled, &voicing_spatial,
            &voicing_p3_meter_enabled);
        if (err != ESP_OK) {
            cJSON_Delete(body);
            return send_error_json(req, 500, "cannot load Character profile");
        }
    }

    cJSON *mode = cJSON_GetObjectItem(body, "mode");
    if (mode && cJSON_IsNumber(mode)) {
        const int m = mode->valueint;
        if (m == DSP_CHARACTER_NEARFIELD || m == DSP_CHARACTER_ROOM) {
            if ((current.mode == DSP_CHARACTER_NEARFIELD ||
                 current.mode == DSP_CHARACTER_ROOM) &&
                current.mode != (dsp_character_mode_t)m) {
                err = save_character_profile(current.mode);
                if (err != ESP_OK) {
                    cJSON_Delete(body);
                    return send_error_json(req, 500, "cannot save previous Character profile");
                }
            }
            apply_voicing_profile = true;
            v8_profile_selected = true;
            err = character_profile_selection_state(
                (dsp_character_mode_t)m,
                &current, &voicing_hf_a_enabled, &voicing_hf_b_enabled,
                &voicing_hf_a_strength, &voicing_hf_b_strength,
                &voicing_bass_max_db, &voicing_hf_v2, &voicing_v8,
                &voicing_loudness_enabled, &voicing_spatial,
                &voicing_p3_meter_enabled);
            if (err != ESP_OK) {
                cJSON_Delete(body);
                return send_error_json(req, 500, "cannot load Character profile");
            }
        } else if (m == DSP_CHARACTER_CUSTOM) {
            if (current.mode == DSP_CHARACTER_NEARFIELD ||
                current.mode == DSP_CHARACTER_ROOM) {
                err = save_character_profile(current.mode);
                if (err != ESP_OK) {
                    cJSON_Delete(body);
                    return send_error_json(req, 500, "cannot save previous Character profile");
                }
            }
            current.mode = DSP_CHARACTER_CUSTOM;
        } else {
            cJSON_Delete(body);
            return send_error_json(req, 400, "mode must be 0, 1 or 2");
        }
    }

    cJSON *v;
    v = cJSON_GetObjectItem(body, "enabled");
    if (v && cJSON_IsBool(v)) current.enabled = cJSON_IsTrue(v);

    v = cJSON_GetObjectItem(body, "warmth_pct");
    if (v && cJSON_IsNumber(v)) current.warmth_pct = (float)v->valuedouble;
    v = cJSON_GetObjectItem(body, "detail_pct");
    if (v && cJSON_IsNumber(v)) current.detail_pct = (float)v->valuedouble;
    v = cJSON_GetObjectItem(body, "drive_pct");
    if (v && cJSON_IsNumber(v)) current.drive_pct = (float)v->valuedouble;
    v = cJSON_GetObjectItem(body, "hf_presence_pct");
    if (!v) v = cJSON_GetObjectItem(body, "hf_air_pct"); /* legacy API alias */
    if (v && cJSON_IsNumber(v)) current.air_pct = (float)v->valuedouble;

    v = cJSON_GetObjectItem(body, "harmonic_interaction_enabled");
    if (v && cJSON_IsBool(v))
        current.harmonic_interaction_enabled = cJSON_IsTrue(v);
    v = cJSON_GetObjectItem(body, "harmonic_interaction_pct");
    if (v && cJSON_IsNumber(v))
        current.harmonic_interaction_pct = (float)v->valuedouble;

    v = cJSON_GetObjectItem(body, "dynamic_saturation_enabled");
    if (v && cJSON_IsBool(v))
        current.dynamic_saturation_enabled = cJSON_IsTrue(v);
    v = cJSON_GetObjectItem(body, "dynamic_saturation_pct");
    if (v && cJSON_IsNumber(v))
        current.dynamic_saturation_pct = (float)v->valuedouble;

    cJSON *hf_a_item = cJSON_GetObjectItem(body, "hf_a_enabled");
    cJSON *hf_b_item = cJSON_GetObjectItem(body, "hf_b_enabled");
    cJSON *hf_a_strength_item = cJSON_GetObjectItem(body, "hf_a_strength_pct");
    cJSON *hf_b_strength_item = cJSON_GetObjectItem(body, "hf_b_strength_pct");
    const bool update_hf_a = apply_voicing_profile || cJSON_IsBool(hf_a_item);
    const bool update_hf_b = apply_voicing_profile || cJSON_IsBool(hf_b_item);
    const bool update_hf_a_strength =
        apply_voicing_profile || cJSON_IsNumber(hf_a_strength_item);
    const bool update_hf_b_strength =
        apply_voicing_profile || cJSON_IsNumber(hf_b_strength_item);

    if ((hf_a_strength_item && (!cJSON_IsNumber(hf_a_strength_item) ||
            hf_a_strength_item->valuedouble < 0.0 || hf_a_strength_item->valuedouble > 100.0)) ||
        (hf_b_strength_item && (!cJSON_IsNumber(hf_b_strength_item) ||
            hf_b_strength_item->valuedouble < 0.0 || hf_b_strength_item->valuedouble > 100.0))) {
        cJSON_Delete(body);
        return send_error_json(req, 400, "HF strength must be between 0 and 100 percent");
    }

    const bool hf_a_value = apply_voicing_profile
        ? voicing_hf_a_enabled : (update_hf_a && cJSON_IsTrue(hf_a_item));
    const bool hf_b_value = apply_voicing_profile
        ? voicing_hf_b_enabled : (update_hf_b && cJSON_IsTrue(hf_b_item));
    const uint8_t hf_a_strength_value = apply_voicing_profile
        ? voicing_hf_a_strength
        : (update_hf_a_strength
            ? (uint8_t)(hf_a_strength_item->valuedouble + 0.5) : 0U);
    const uint8_t hf_b_strength_value = apply_voicing_profile
        ? voicing_hf_b_strength
        : (update_hf_b_strength
            ? (uint8_t)(hf_b_strength_item->valuedouble + 0.5) : 0U);

    cJSON *hf_v2_soft_item = cJSON_GetObjectItem(body, "hf_v2_soft_decision_enabled");
    cJSON *hf_v2_link_item = cJSON_GetObjectItem(body, "hf_v2_stereo_link_enabled");
    cJSON *hf_v2_flux_item = cJSON_GetObjectItem(body, "hf_v2_spectral_flux_enabled");
    if ((hf_v2_soft_item && !cJSON_IsBool(hf_v2_soft_item)) ||
        (hf_v2_link_item && !cJSON_IsBool(hf_v2_link_item)) ||
        (hf_v2_flux_item && !cJSON_IsBool(hf_v2_flux_item))) {
        cJSON_Delete(body);
        return send_error_json(req, 400, "HF V2 controls must be boolean");
    }
    const bool update_hf_v2_soft = apply_voicing_profile || hf_v2_soft_item != NULL;
    const bool update_hf_v2_link = apply_voicing_profile || hf_v2_link_item != NULL;
    const bool update_hf_v2_flux = apply_voicing_profile || hf_v2_flux_item != NULL;
    dsp_character_hf_v2_t hf_v2_current = DSP_HF_V2_DEFAULTS;
    (void)dsp_engine_get_character_hf_v2(&hf_v2_current);
    const dsp_character_hf_v2_t hf_v2_previous = hf_v2_current;
    if (apply_voicing_profile) {
        hf_v2_current = voicing_hf_v2;
    } else {
        if (update_hf_v2_soft)
            hf_v2_current.soft_decision_enabled = cJSON_IsTrue(hf_v2_soft_item);
        if (update_hf_v2_link)
            hf_v2_current.stereo_link_enabled = cJSON_IsTrue(hf_v2_link_item);
        if (update_hf_v2_flux)
            hf_v2_current.spectral_flux_enabled = cJSON_IsTrue(hf_v2_flux_item);
    }

    cJSON_Delete(body);

    bool old_a = false, old_b = false;
    uint8_t old_a_strength = 0, old_b_strength = 0;
    (void)dsp_engine_get_character_hf(
        &old_a, &old_b, &old_a_strength, &old_b_strength);

    const bool hf_switch_changed =
        (update_hf_a && hf_a_value != old_a) ||
        (update_hf_b && hf_b_value != old_b);
    const bool hf_v2_changed =
        hf_v2_current.soft_decision_enabled != hf_v2_previous.soft_decision_enabled ||
        hf_v2_current.stereo_link_enabled != hf_v2_previous.stereo_link_enabled ||
        hf_v2_current.spectral_flux_enabled != hf_v2_previous.spectral_flux_enabled;
    const bool needs_transition =
        apply_voicing_profile || v8_profile_selected ||
        current.enabled != previous.enabled ||
        current.mode != previous.mode ||
        hf_switch_changed || hf_v2_changed;

    if (needs_transition)
        begin_audio_config_transition();

    err = dsp_engine_set_character(&current);
    if (err == ESP_OK && v8_profile_selected)
        err = dsp_engine_set_character_v8_config(&voicing_v8);
    if (err == ESP_OK &&
        (update_hf_a || update_hf_b || update_hf_a_strength || update_hf_b_strength)) {
        err = dsp_engine_set_character_hf(
            update_hf_a ? hf_a_value : old_a,
            update_hf_b ? hf_b_value : old_b,
            update_hf_a_strength ? hf_a_strength_value : old_a_strength,
            update_hf_b_strength ? hf_b_strength_value : old_b_strength);
    }
    if (err == ESP_OK && (update_hf_v2_soft || update_hf_v2_link || update_hf_v2_flux))
        err = dsp_engine_set_character_hf_v2(&hf_v2_current);
    if (err == ESP_OK && apply_voicing_profile)
        err = dsp_engine_set_dynamic_loudness(voicing_loudness_enabled);
    if (err == ESP_OK && apply_voicing_profile)
        err = dsp_engine_set_dynamic_bass_max_db(voicing_bass_max_db);
    if (err == ESP_OK && apply_voicing_profile && g_stereo_ctx)
        stereo_spatial_set_config(g_stereo_ctx, &voicing_spatial);
    if (err == ESP_OK && apply_voicing_profile)
        err = dsp_engine_set_character_v8_p3_meter(voicing_p3_meter_enabled);
    if (err == ESP_OK && apply_voicing_profile)
        err = dsp_engine_set_character_diagnostics(
            DSP_CHARACTER_STAGE_MASK_ALL, DSP_CHARACTER_FEATURE_MASK_ALL);

    if (needs_transition)
        end_audio_config_transition();

    if (err != ESP_OK)
        return send_error_json(req, 400, "invalid Character/HF parameters");

    err = apply_voicing_profile
        ? save_active_character_profile()
        : schedule_active_character_profile_save();
    if (err != ESP_OK)
        return send_error_json(req, 500, "cannot persist active Character profile");

    return send_state(req);
}


// ---------------------------------------------------------------------------
// Spatial
// ---------------------------------------------------------------------------

static esp_err_t api_spatial_handler(
    httpd_req_t *req
)
{
    char buf[256];

    if (read_body(
            req,
            buf,
            sizeof(buf)
        ) != ESP_OK) {

        return ESP_FAIL;
    }


    cJSON *body =
        cJSON_Parse(buf);


    if (!body)
        return send_error_json(
            req,
            400,
            "invalid json"
        );


    cJSON *mode =
        cJSON_GetObjectItem(
            body,
            "mode"
        );


    if (!cJSON_IsNumber(mode) ||
        mode->valueint < 0 ||
        mode->valueint >
            STEREO_SPATIAL_MODE_WIDE) {

        cJSON_Delete(body);

        return send_error_json(
            req,
            400,
            "expected 'mode' (0: OFF, 1: NATURAL, 2: WIDE)"
        );
    }


    if (g_stereo_ctx) {

        stereo_spatial_config_t cfg;

        stereo_spatial_get_config(
            g_stereo_ctx,
            &cfg
        );


        cfg.mode =
            (stereo_spatial_mode_t)
            mode->valueint;


        cJSON *w_eq =
            cJSON_GetObjectItem(
                body,
                "enable_width_eq"
            );


        if (w_eq) {

            cfg.enable_width_eq =
                cJSON_IsTrue(w_eq) ||
                (
                    cJSON_IsNumber(w_eq) &&
                    w_eq->valueint == 1
                );
        }


        cJSON *decorr =
            cJSON_GetObjectItem(
                body,
                "enable_decorrelator"
            );


        if (decorr) {

            cfg.enable_decorrelator =
                cJSON_IsTrue(decorr) ||
                (
                    cJSON_IsNumber(decorr) &&
                    decorr->valueint == 1
                );
        }


        begin_audio_config_transition();
        stereo_spatial_set_config(
            g_stereo_ctx,
            &cfg
        );
        end_audio_config_transition();
    }


    cJSON_Delete(body);

    esp_err_t profile_err = schedule_active_character_profile_save();
    if (profile_err != ESP_OK)
        return send_error_json(req, 500, "cannot persist active Character profile");
    return send_state(req);
}


// ---------------------------------------------------------------------------
// Select preset
// ---------------------------------------------------------------------------

static esp_err_t api_select_handler(
    httpd_req_t *req
)
{
    char buf[128];

    cJSON *body =
        parse_request_json(
            req,
            buf,
            sizeof(buf)
        );


    if (!body)
        return send_error_json(
            req,
            400,
            "invalid or empty json"
        );


    cJSON *preset =
        cJSON_GetObjectItem(
            body,
            "preset"
        );


    if (!cJSON_IsNumber(preset) ||
        preset->valueint < 0 ||
        preset->valueint >= DSP_NUM_PRESETS) {

        cJSON_Delete(body);

        return send_error_json(
            req,
            400,
            "invalid 'preset'"
        );
    }


    const dsp_preset_id_t selected = (dsp_preset_id_t)preset->valueint;
    esp_err_t err = save_active_character_profile();
    if (err != ESP_OK) {
        cJSON_Delete(body);
        return send_error_json(req, 500, "cannot save active Character profile before preset switch");
    }
    begin_audio_config_transition();
    err = dsp_engine_select_preset(selected);
    if (err == ESP_OK)
        err = apply_preset_options(selected);
    if (err == ESP_OK)
        err = load_active_character_profile_or_seed();
    end_audio_config_transition();

    cJSON_Delete(body);
    if (err != ESP_OK)
        return send_error_json(req, 500, "cannot load preset options");

    return send_state(req);
}


// ---------------------------------------------------------------------------
// PEQ Band
// ---------------------------------------------------------------------------

static esp_err_t api_band_handler(
    httpd_req_t *req
)
{
    char buf[256];

    cJSON *body =
        parse_request_json(
            req,
            buf,
            sizeof(buf)
        );


    if (!body)
        return send_error_json(
            req,
            400,
            "invalid or empty json"
        );


    cJSON *band =
        cJSON_GetObjectItem(
            body,
            "band"
        );

    cJSON *freq =
        cJSON_GetObjectItem(
            body,
            "freq"
        );

    cJSON *gain =
        cJSON_GetObjectItem(
            body,
            "gain_db"
        );

    cJSON *q =
        cJSON_GetObjectItem(
            body,
            "q"
        );


    if (!cJSON_IsNumber(band) ||
        !cJSON_IsNumber(freq) ||
        !cJSON_IsNumber(gain) ||
        !cJSON_IsNumber(q)) {

        cJSON_Delete(body);

        return send_error_json(
            req,
            400,
            "expected band, freq, gain_db, q"
        );
    }


    dsp_preset_id_t target =
        get_target_preset(body);


    esp_err_t err =
        dsp_engine_set_band(
            target,
            (uint8_t)band->valueint,
            (float)freq->valuedouble,
            (float)gain->valuedouble,
            (float)q->valuedouble
        );


    cJSON_Delete(body);


    if (err != ESP_OK)
        return send_error_json(
            req,
            400,
            "invalid band parameters"
        );


    return send_state(req);
}


// ---------------------------------------------------------------------------
// Shelf
// ---------------------------------------------------------------------------

static esp_err_t api_shelf_handler(
    httpd_req_t *req
)
{
    char buf[256];

    cJSON *body =
        parse_request_json(
            req,
            buf,
            sizeof(buf)
        );


    if (!body)
        return send_error_json(
            req,
            400,
            "invalid or empty json"
        );


    cJSON *freq =
        cJSON_GetObjectItem(
            body,
            "freq"
        );

    cJSON *gain =
        cJSON_GetObjectItem(
            body,
            "gain_db"
        );


    if (!cJSON_IsNumber(freq) ||
        !cJSON_IsNumber(gain)) {

        cJSON_Delete(body);

        return send_error_json(
            req,
            400,
            "expected freq, gain_db"
        );
    }


    dsp_preset_id_t target =
        get_target_preset(body);


    esp_err_t err = dsp_engine_set_shelf(
        target,
        (float)freq->valuedouble,
        (float)gain->valuedouble
    );

    cJSON_Delete(body);
    if (err != ESP_OK)
        return send_error_json(req, 400, "invalid shelf parameters");

    return send_state(req);
}


// ---------------------------------------------------------------------------
// Master
// ---------------------------------------------------------------------------

static esp_err_t api_master_handler(
    httpd_req_t *req
)
{
    char buf[128];

    cJSON *body =
        parse_request_json(
            req,
            buf,
            sizeof(buf)
        );


    if (!body)
        return send_error_json(
            req,
            400,
            "invalid or empty json"
        );


    cJSON *gain =
        cJSON_GetObjectItem(
            body,
            "gain_db"
        );


    if (!cJSON_IsNumber(gain)) {

        cJSON_Delete(body);

        return send_error_json(
            req,
            400,
            "expected gain_db"
        );
    }


    dsp_preset_id_t target =
        get_target_preset(body);


    esp_err_t err = dsp_engine_set_master(
        target,
        (float)gain->valuedouble
    );

    cJSON_Delete(body);
    if (err != ESP_OK)
        return send_error_json(req, 400, "invalid master gain");

    return send_state(req);
}


// ---------------------------------------------------------------------------
// SAVE
//
// Save DSP bypass, PEQ, master gain, Analog Character, HF A/B,
// Adaptive Sub Bass, Stereo Spatial, legacy Character masks and V8 controls
// as a per-preset snapshot.
// ---------------------------------------------------------------------------

static esp_err_t api_save_handler(
    httpd_req_t *req
)
{
    char buf[128];

    cJSON *body =
        parse_request_json(
            req,
            buf,
            sizeof(buf)
        );


    dsp_preset_id_t target =
        get_target_preset(body);


    if (body)
        cJSON_Delete(body);


    /* Flush a pending Character A/B edit before writing the preset copy.
     * The independent profile snapshot remains authoritative after reboot. */
    esp_err_t err = save_active_character_profile();
    if (err != ESP_OK)
        return send_error_json(req, 500, "cannot save active Character profile before preset save");

    // Save PEQ and preset-scoped options.
    err = dsp_engine_save_preset(target);


    if (err != ESP_OK)
        return send_error_json(
            req,
            500,
            "nvs preset write failed"
        );


    err = save_preset_options(target);
    if (err != ESP_OK)
        return send_error_json(req, 500, "nvs preset options write failed");

    return send_state(req);
}


// ---------------------------------------------------------------------------
// RESET
// ---------------------------------------------------------------------------

static esp_err_t api_reset_handler(
    httpd_req_t *req
)
{
    char buf[128];

    cJSON *body =
        parse_request_json(
            req,
            buf,
            sizeof(buf)
        );


    dsp_preset_id_t target =
        get_target_preset(body);


    if (body)
        cJSON_Delete(body);


    const bool active_target = (target == dsp_engine_get_active_preset());
    esp_err_t err = ESP_OK;

    /* Preserve the active A/B snapshot before a reset overwrites the runtime
     * Character values that the profile currently supplies. */
    if (active_target) {
        err = save_active_character_profile();
        if (err != ESP_OK)
            return send_error_json(req, 500, "cannot save active Character profile before reset");
        begin_audio_config_transition();
    }

    err = dsp_engine_reset_preset(target);
    if (err == ESP_OK)
        err = reset_preset_options(target);
    if (err == ESP_OK && active_target)
        err = load_active_character_profile_or_seed();

    if (active_target)
        end_audio_config_transition();

    if (err != ESP_OK)
        return send_error_json(req, 500, "preset reset failed");

    return send_state(req);
}


// ---------------------------------------------------------------------------
// Registration
// ---------------------------------------------------------------------------

esp_err_t dsp_api_register(
    httpd_handle_t server
)
{
    if (!server)
        return ESP_ERR_INVALID_ARG;

    if (!s_character_profile_save_task) {
        BaseType_t task_ok = xTaskCreatePinnedToCore(
            character_profile_save_worker,
            "char_profile_nvs",
            3072,
            NULL,
            tskIDLE_PRIORITY + 1,
            &s_character_profile_save_task,
            0);
        if (task_ok != pdPASS) {
            s_character_profile_save_task = NULL;
            ESP_LOGW(TAG, "Character profile worker unavailable; saves will be synchronous");
        }
    }

    /* Restore the independent analog-device selection before audio routes are used. */
    esp_err_t model_err = load_analog_device_model();
    if (model_err != ESP_OK)
        ESP_LOGW(TAG, "Analog Device Model restore failed: %s; using v8.5.1 baseline",
                 esp_err_to_name(model_err));

    /* Capture the old shared Character once for V1/missing-preset migration. */
    s_legacy_character_valid =
        (dsp_engine_get_character(&s_legacy_character) == ESP_OK);

    /* NVS + Stereo Spatial are initialized before the DSP routes register. */
    esp_err_t options_err = apply_preset_options(dsp_engine_get_active_preset());
    if (options_err != ESP_OK)
        ESP_LOGW(TAG, "Active preset options load failed: %s",
                 esp_err_to_name(options_err));
    else {
        options_err = load_active_character_profile_or_seed();
        if (options_err != ESP_OK)
            ESP_LOGW(TAG, "Active Character profile restore failed: %s",
                     esp_err_to_name(options_err));
    }

    static const httpd_uri_t routes[] = {

        {
            .uri = "/dsp",
            .method = HTTP_GET,
            .handler = dsp_page_handler
        },

        {
            .uri = "/api/dsp/state",
            .method = HTTP_GET,
            .handler = api_state_handler
        },

        {
            .uri = "/api/dsp/enabled",
            .method = HTTP_POST,
            .handler = api_enabled_handler
        },

        {
            .uri = "/api/dsp/analog_model",
            .method = HTTP_POST,
            .handler = api_analog_device_model_handler
        },

        {
            .uri = "/api/dsp/analog_diag",
            .method = HTTP_GET,
            .handler = api_analog_device_diag_handler
        },

        {
            .uri = "/api/dsp/character",
            .method = HTTP_POST,
            .handler = api_character_handler
        },

        {
            .uri = "/api/dsp/loudness",
            .method = HTTP_POST,
            .handler = api_loudness_handler
        },

        {
            .uri = "/api/dsp/character_diag",
            .method = HTTP_GET,
            .handler = api_character_diag_handler
        },

        {
            .uri = "/api/dsp/character_v8",
            .method = HTTP_GET,
            .handler = api_character_v8_handler
        },

        {
            .uri = "/api/dsp/character_v8",
            .method = HTTP_POST,
            .handler = api_character_v8_handler
        },

        {
            .uri = "/api/dsp/character_v8_p3",
            .method = HTTP_GET,
            .handler = api_character_v8_p3_handler
        },

        {
            .uri = "/api/dsp/character_v8_p3",
            .method = HTTP_POST,
            .handler = api_character_v8_p3_handler
        },

        {
            .uri = "/api/dsp/character_diag",
            .method = HTTP_POST,
            .handler = api_character_diag_handler
        },

        {
            .uri = "/api/dsp/spatial",
            .method = HTTP_POST,
            .handler = api_spatial_handler
        },

        {
            .uri = "/api/dsp/select",
            .method = HTTP_POST,
            .handler = api_select_handler
        },

        {
            .uri = "/api/dsp/band",
            .method = HTTP_POST,
            .handler = api_band_handler
        },

        {
            .uri = "/api/dsp/shelf",
            .method = HTTP_POST,
            .handler = api_shelf_handler
        },

        {
            .uri = "/api/dsp/master",
            .method = HTTP_POST,
            .handler = api_master_handler
        },

        {
            .uri = "/api/dsp/save",
            .method = HTTP_POST,
            .handler = api_save_handler
        },

        {
            .uri = "/api/dsp/reset",
            .method = HTTP_POST,
            .handler = api_reset_handler
        },
    };


    for (
        size_t i = 0;
        i < sizeof(routes) / sizeof(routes[0]);
        i++
    ) {

        esp_err_t err =
            httpd_register_uri_handler(
                server,
                &routes[i]
            );


        if (err != ESP_OK) {

            ESP_LOGE(
                TAG,
                "Failed to register %s: %s",
                routes[i].uri,
                esp_err_to_name(err)
            );

            return err;
        }
    }


    ESP_LOGI(
        TAG,
        "DSP API registered: /dsp + /api/dsp/*"
    );


    return ESP_OK;
}