#ifndef EDGEVISION_PRESENCE_RULE_H
#define EDGEVISION_PRESENCE_RULE_H

#include <chrono>

// 只有新鲜的检测结果才推动进入和离开计时。视频中断时保留已建立的风险。
class PresenceRule {
public:
    using Clock = std::chrono::steady_clock;
    enum class Change { None, Entered, Cleared };

    Change observe(bool inside, Clock::time_point now)
    {
        using namespace std::chrono_literals;
        if (last_sample_ != unset && now - last_sample_ > 1s)
            pending_since_ = unset;
        last_sample_ = now;

        if (inside == active_ || (!active_ && now < cooldown_until_)) {
            pending_since_ = unset;
            return Change::None;
        }
        if (pending_since_ == unset)
            pending_since_ = now;
        const auto dwell = active_ ? 1000ms : 500ms;
        if (now - pending_since_ < dwell)
            return Change::None;

        pending_since_ = unset;
        active_ = inside;
        if (active_)
            return Change::Entered;

        cooldown_until_ = now + 3s;
        return Change::Cleared;
    }

    void interrupt()
    {
        pending_since_ = unset;
        last_sample_ = unset;
    }

private:
    static constexpr auto unset = Clock::time_point::min();
    bool active_ = false;
    Clock::time_point pending_since_ = unset;
    Clock::time_point last_sample_ = unset;
    Clock::time_point cooldown_until_ = unset;
};

#endif
