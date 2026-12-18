#ifndef EDGEVISION_MOTION_RULE_H
#define EDGEVISION_MOTION_RULE_H

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <optional>

using Acceleration = std::array<double, 3>;

struct MotionChange {
    bool active;
    double angle_degrees;
};

class MotionRule {
public:
    using Clock = std::chrono::steady_clock;

    bool calibrated() const { return reference_.has_value(); }
    const std::optional<Acceleration>& reference() const { return reference_; }

    bool restore_reference(const Acceleration& sample)
    {
        if (reference_ || !stationary_magnitude(sample))
            return false;
        reference_ = sample;
        return true;
    }

    std::optional<MotionChange> observe(const Acceleration& sample, Clock::time_point now)
    {
        using namespace std::chrono_literals;
        if (previous_sample_ && now - *previous_sample_ > 250ms)
            interrupt();
        previous_sample_ = now;

        if (!reference_) {
            calibrate(sample, now);
            return std::nullopt;
        }

        if (!filtered_)
            filtered_ = sample;
        for (std::size_t i = 0; i < sample.size(); ++i)
            (*filtered_)[i] += 0.25 * (sample[i] - (*filtered_)[i]);

        const auto magnitude = norm(*filtered_);
        if (magnitude < 1.0) {
            pending_since_.reset();
            return std::nullopt;
        }
        const auto& a = *filtered_;
        const auto& b = *reference_;
        const double cosine = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (magnitude * norm(b));
        constexpr double radians_to_degrees = 180.0 / 3.141592653589793;
        const double angle = std::acos(std::clamp(cosine, -1.0, 1.0)) * radians_to_degrees;
        if (active_ ? angle >= 8.0 : angle <= 15.0) {
            pending_since_.reset();
            return std::nullopt;
        }
        if (!pending_since_)
            pending_since_ = now;
        if (now - *pending_since_ < (active_ ? 1s : 500ms))
            return std::nullopt;

        active_ = !active_;
        pending_since_.reset();
        return MotionChange{active_, angle};
    }

    // 传感器断开时保留已触发的告警，直到重新采到足够的恢复样本。
    void interrupt()
    {
        previous_sample_.reset();
        pending_since_.reset();
        filtered_.reset();
        calibration_since_.reset();
    }

private:
    static double norm(const Acceleration& v) { return std::hypot(v[0], v[1], v[2]); }
    static bool stationary_magnitude(const Acceleration& sample)
    {
        // The magnitude rejects motion during calibration and accepts every gravity direction.
        return std::abs(norm(sample) - 9.80665) <= 2.0;
    }

    void calibrate(const Acceleration& sample, Clock::time_point now)
    {
        using namespace std::chrono_literals;
        if (!stationary_magnitude(sample)) {
            calibration_since_.reset();
            return;
        }

        const double delta = std::hypot(sample[0] - anchor_[0], sample[1] - anchor_[1],
                                        sample[2] - anchor_[2]);
        if (!calibration_since_ || delta > 0.8) {
            calibration_since_ = now;
            anchor_ = sample;
            reference_sum_ = {};
            count_ = 0;
        }

        ++count_;
        for (std::size_t i = 0; i < sample.size(); ++i)
            reference_sum_[i] += sample[i];
        if (now - *calibration_since_ >= 1s) {
            for (auto& axis : reference_sum_)
                axis /= count_;
            reference_ = reference_sum_;
        }
    }

    Acceleration anchor_{};
    Acceleration reference_sum_{};
    unsigned int count_ = 0;
    std::optional<Acceleration> reference_;
    std::optional<Acceleration> filtered_;
    std::optional<Clock::time_point> calibration_since_;
    std::optional<Clock::time_point> previous_sample_;
    std::optional<Clock::time_point> pending_since_;
    bool active_ = false;
};

#endif
