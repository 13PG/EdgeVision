#ifndef EDGEVISION_VISION_H
#define EDGEVISION_VISION_H

#include "alarm_events.h"

#include <cstdint>
#include <functional>
#include <string>
#include <string_view>

struct Region {
    float left = 0.25f;
    float top = 0.25f;
    float right = 0.75f;
    float bottom = 1.0f;
};

struct VisionOptions {
    Region region;
    float confidence = 0.5f;
    std::uint16_t preview_port = 0;
    std::string imu;
    std::string imu_reference;
    std::string ack_token_file;
    std::function<AlarmState()> alarm_state;
    bool config_fallback = false;
    bool use_rga = false;
    unsigned int benchmark_frames = 0;
};

using AlarmHandler = std::function<bool(Event, RiskSource)>;

bool parse_region(std::string_view text, Region& region);
bool parse_confidence(std::string_view text, float& confidence);
bool detect_people_in_file(const std::string& model, const std::string& image,
                           const std::string& output, float confidence, bool use_rga = false);
bool monitor_people(const std::string& device, const std::string& model,
                    const std::string& event_directory, const VisionOptions& options,
                    const AlarmHandler& on_event,
                    const std::function<bool()>& should_stop);

#endif
