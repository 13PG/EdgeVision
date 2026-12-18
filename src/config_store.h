#ifndef EDGEVISION_CONFIG_STORE_H
#define EDGEVISION_CONFIG_STORE_H

#include <functional>
#include <string>

struct Config {
    bool buzzer_enabled = true;
    float left = 0.25f;
    float top = 0.25f;
    float right = 0.75f;
    float bottom = 1.0f;
    float confidence = 0.5f;
};

bool load_config(const std::string& path, Config& config);
bool save_config(const std::string& path, const Config& config);
bool load_eeprom_config(const std::string& device, Config& config);
bool update_eeprom_config(const std::string& device, Config& config,
                          const std::function<void(Config&)>& update);

#endif
