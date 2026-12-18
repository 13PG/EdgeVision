#ifndef EDGEVISION_IMU_H
#define EDGEVISION_IMU_H

#include "motion_rule.h"

#include <atomic>
#include <functional>
#include <string>
#include <thread>

class ImuWorker {
public:
    using Handler = std::function<bool(MotionChange, MotionRule::Clock::time_point)>;

    ImuWorker(const std::string& source, Handler on_change, const std::string& reference_file = {});
    ~ImuWorker();
    bool failed() const { return failed_.load(); }
    bool available() const { return available_.load(); }
    bool calibrated() const { return calibrated_.load(); }
    bool reference_saved() const { return reference_saved_.load(); }

private:
    void monitor(const std::string& source, const Handler& on_change, const std::string& reference_file);

    std::atomic_bool stopping_{false};
    std::atomic_bool failed_{false};
    std::atomic_bool available_{false};
    std::atomic_bool calibrated_{false};
    std::atomic_bool reference_saved_{false};
    std::thread thread_;
};

#endif
