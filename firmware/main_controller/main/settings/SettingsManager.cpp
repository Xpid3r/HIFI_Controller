#include "settings/SettingsManager.h"

#include <algorithm>
#include <cmath>

#include "config.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

namespace {
constexpr const char* TAG = "SettingsManager";
constexpr const char* kNamespace = "hifi_cfg";
constexpr const char* kKeyPreferredSource = "pref_src";
constexpr const char* kKeyVolumeTenthDb = "vol_tenth";
constexpr const char* kKeyLegacyLineInTrimTenthDb = "lin_trim";
constexpr const char* kKeyEqEnabled = "eq_en";
constexpr const char* kKeyEqBandTenthDb[config::kEqBandCount] = {"eq_b0", "eq_b1", "eq_b2", "eq_b3",
                                                                 "eq_b4", "eq_b5", "eq_b6"};
constexpr const char* kKeyCustomEqBandTenthDb[config::kEqBandCount] = {"eq_c0", "eq_c1", "eq_c2", "eq_c3",
                                                                       "eq_c4", "eq_c5", "eq_c6"};
constexpr const char* kKeyCustomEqSaved = "eq_c_sv";
constexpr const char* kKeyBrightness = "bright";
constexpr const char* kKeyLightsEnabled = "lights";
constexpr const char* kKeyLightMode = "light_md";
constexpr const char* kKeyFixedLightHue = "light_hue";
constexpr const char* kKeyFixedLightRed = "light_r";
constexpr const char* kKeyFixedLightGreen = "light_g";
constexpr const char* kKeyFixedLightBlue = "light_b";
constexpr const char* kKeyRainbowSpeed = "rb_spd";

uint8_t readU8OrDefault(nvs_handle_t handle, const char* key, const uint8_t defaultValue) {
    uint8_t value = defaultValue;
    if (nvs_get_u8(handle, key, &value) != ESP_OK) {
        value = defaultValue;
    }
    return value;
}

int32_t readI32OrDefault(nvs_handle_t handle, const char* key, const int32_t defaultValue) {
    int32_t value = defaultValue;
    if (nvs_get_i32(handle, key, &value) != ESP_OK) {
        value = defaultValue;
    }
    return value;
}
}  // namespace

bool SettingsManager::init() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS needed erase/re-init");
        ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_flash_erase());
        err = nvs_flash_init();
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init NVS: %s", esp_err_to_name(err));
        return false;
    }

    initialized_ = true;
    return true;
}

PersistentSettings SettingsManager::loadSettings() {
    PersistentSettings settings {};

    if (!initialized_) {
        ESP_LOGW(TAG, "loadSettings called before init, using defaults");
        pendingSettings_ = settings;
        return settings;
    }

    nvs_handle_t handle = 0;
    const esp_err_t openErr = nvs_open(kNamespace, NVS_READONLY, &handle);
    if (openErr != ESP_OK) {
        ESP_LOGI(TAG, "No saved settings yet, using defaults");
        pendingSettings_ = settings;
        return settings;
    }

    settings.preferredSource =
        static_cast<AudioSource>(readU8OrDefault(handle, kKeyPreferredSource, static_cast<uint8_t>(AudioSource::LineIn1)));
    settings.preferredSource = normalizeSelectableAudioSource(settings.preferredSource);
    settings.volumeDb = static_cast<float>(readI32OrDefault(
                            handle,
                            kKeyVolumeTenthDb,
                            static_cast<int32_t>(config::kDefaultVolumeDb * 10.0f))) /
                        10.0f;
    const float legacyLineInTrimDb =
        static_cast<float>(readI32OrDefault(handle, kKeyLegacyLineInTrimTenthDb, 0)) / 10.0f;
    settings.volumeDb = std::clamp(settings.volumeDb + legacyLineInTrimDb, config::kVolumeMinDb, config::kVolumeMaxDb);
    settings.eqEnabled = readU8OrDefault(handle, kKeyEqEnabled, config::kDefaultEqEnabled ? 1U : 0U) != 0U;
    for (std::size_t index = 0; index < config::kEqBandCount; ++index) {
        settings.eqBandGainDb[index] =
            static_cast<float>(readI32OrDefault(handle, kKeyEqBandTenthDb[index], 0)) / 10.0f;
        settings.eqBandGainDb[index] =
            std::clamp(settings.eqBandGainDb[index], config::kEqBandMinDb, config::kEqBandMaxDb);
        settings.customEqBandGainDb[index] =
            static_cast<float>(readI32OrDefault(handle, kKeyCustomEqBandTenthDb[index], 0)) / 10.0f;
        settings.customEqBandGainDb[index] =
            std::clamp(settings.customEqBandGainDb[index], config::kEqBandMinDb, config::kEqBandMaxDb);
    }
    settings.customEqPresetSaved = readU8OrDefault(handle, kKeyCustomEqSaved, 0U) != 0U;
    settings.screenBrightness = readU8OrDefault(handle, kKeyBrightness, config::kDefaultScreenBrightness);
    settings.lightsEnabled = readU8OrDefault(handle, kKeyLightsEnabled, config::kDefaultLightsEnabled ? 1U : 0U) != 0U;
    const uint8_t lightMode = readU8OrDefault(handle, kKeyLightMode, static_cast<uint8_t>(LightMode::Temperature));
    settings.lightMode =
        lightMode <= static_cast<uint8_t>(LightMode::Rainbow) ? static_cast<LightMode>(lightMode) : LightMode::Temperature;
    settings.fixedLightHue = readU8OrDefault(handle, kKeyFixedLightHue, settings.fixedLightHue);
    settings.fixedLightRed = readU8OrDefault(handle, kKeyFixedLightRed, settings.fixedLightRed);
    settings.fixedLightGreen = readU8OrDefault(handle, kKeyFixedLightGreen, settings.fixedLightGreen);
    settings.fixedLightBlue = readU8OrDefault(handle, kKeyFixedLightBlue, settings.fixedLightBlue);
    settings.rainbowSpeed = std::clamp<uint8_t>(readU8OrDefault(handle, kKeyRainbowSpeed, settings.rainbowSpeed), 1U, 100U);

    nvs_close(handle);

    pendingSettings_ = settings;
    ESP_LOGI(TAG,
             "Loaded settings: preferred=%s volume=%.1f dB eq=%d brightness=%u lights=%d mode=%s",
             toString(settings.preferredSource),
             static_cast<double>(settings.volumeDb),
             settings.eqEnabled,
             settings.screenBrightness,
             settings.lightsEnabled,
             toString(settings.lightMode));

    if (legacyLineInTrimDb != 0.0f) {
        ESP_LOGI(TAG,
                 "Folded legacy input boost %.1f dB into main volume",
                 static_cast<double>(legacyLineInTrimDb));
    }

    return settings;
}

esp_err_t SettingsManager::saveSettings(const PersistentSettings& settings) {
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }

    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(kNamespace, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS namespace: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_set_u8(handle, kKeyPreferredSource, static_cast<uint8_t>(settings.preferredSource));
    if (err == ESP_OK) {
        err = nvs_set_i32(handle, kKeyVolumeTenthDb, static_cast<int32_t>(std::lround(settings.volumeDb * 10.0f)));
    }
    if (err == ESP_OK) {
        const esp_err_t eraseErr = nvs_erase_key(handle, kKeyLegacyLineInTrimTenthDb);
        if (eraseErr != ESP_OK && eraseErr != ESP_ERR_NVS_NOT_FOUND) {
            err = eraseErr;
        }
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(handle, kKeyEqEnabled, settings.eqEnabled ? 1U : 0U);
    }
    if (err == ESP_OK) {
        for (std::size_t index = 0; index < config::kEqBandCount; ++index) {
            err = nvs_set_i32(handle,
                              kKeyEqBandTenthDb[index],
                              static_cast<int32_t>(std::lround(settings.eqBandGainDb[index] * 10.0f)));
            if (err != ESP_OK) {
                break;
            }
        }
    }
    if (err == ESP_OK) {
        for (std::size_t index = 0; index < config::kEqBandCount; ++index) {
            err = nvs_set_i32(handle,
                              kKeyCustomEqBandTenthDb[index],
                              static_cast<int32_t>(std::lround(settings.customEqBandGainDb[index] * 10.0f)));
            if (err != ESP_OK) {
                break;
            }
        }
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(handle, kKeyCustomEqSaved, settings.customEqPresetSaved ? 1U : 0U);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(handle, kKeyBrightness, settings.screenBrightness);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(handle, kKeyLightsEnabled, settings.lightsEnabled ? 1U : 0U);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(handle, kKeyLightMode, static_cast<uint8_t>(settings.lightMode));
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(handle, kKeyFixedLightHue, settings.fixedLightHue);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(handle, kKeyFixedLightRed, settings.fixedLightRed);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(handle, kKeyFixedLightGreen, settings.fixedLightGreen);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(handle, kKeyFixedLightBlue, settings.fixedLightBlue);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(handle, kKeyRainbowSpeed, settings.rainbowSpeed);
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }

    nvs_close(handle);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to save settings: %s", esp_err_to_name(err));
        return err;
    }

    pendingSettings_ = settings;
    dirty_ = false;
    dirtySince_ = 0;
    ESP_LOGI(TAG, "Settings saved");
    return ESP_OK;
}

void SettingsManager::markDirty(const PersistentSettings& settings) {
    pendingSettings_ = settings;
    dirtySince_ = xTaskGetTickCount();
    dirty_ = true;
}

esp_err_t SettingsManager::saveIfDue(const TickType_t nowTicks) {
    if (!dirty_) {
        return ESP_OK;
    }

    if ((nowTicks - dirtySince_) < pdMS_TO_TICKS(config::kSettingsSaveDelayMs)) {
        return ESP_OK;
    }

    return saveSettings(pendingSettings_);
}

esp_err_t SettingsManager::flush() {
    if (!dirty_) {
        return ESP_OK;
    }

    return saveSettings(pendingSettings_);
}

bool SettingsManager::isDirty() const {
    return dirty_;
}

const PersistentSettings& SettingsManager::currentSettings() const {
    return pendingSettings_;
}
