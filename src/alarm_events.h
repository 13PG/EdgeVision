#ifndef EDGEVISION_ALARM_EVENTS_H
#define EDGEVISION_ALARM_EVENTS_H

enum class Event { RiskDetected, Acknowledge, RiskCleared };
enum class RiskSource { Person, Motion };
enum class AlarmState { Standby, Unacknowledged, Acknowledged };

class AlarmEvents {
public:
    AlarmState apply(Event event, RiskSource source)
    {
        auto& risk = source == RiskSource::Person ? person_ : motion_;
        switch (event) {
        case Event::RiskDetected:
            if (risk == AlarmState::Standby)
                risk = AlarmState::Unacknowledged;
            break;
        case Event::Acknowledge:
            if (person_ == AlarmState::Unacknowledged)
                person_ = AlarmState::Acknowledged;
            if (motion_ == AlarmState::Unacknowledged)
                motion_ = AlarmState::Acknowledged;
            break;
        case Event::RiskCleared:
            risk = AlarmState::Standby;
            break;
        }

        if (person_ == AlarmState::Unacknowledged || motion_ == AlarmState::Unacknowledged)
            return AlarmState::Unacknowledged;
        if (person_ == AlarmState::Acknowledged || motion_ == AlarmState::Acknowledged)
            return AlarmState::Acknowledged;
        return AlarmState::Standby;
    }

private:
    AlarmState person_ = AlarmState::Standby;
    AlarmState motion_ = AlarmState::Standby;
};

#endif
