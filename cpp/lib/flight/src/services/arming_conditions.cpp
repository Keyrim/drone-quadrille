#include "flight/services/arming_conditions.hpp"

#include "attitude/types/attitude_state.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_event.hpp"

#include <optional>
#include <variant>

namespace quadrille::flight
{

void ArmingConditions::take(const FlightEvent &event)
{
    if (const auto *const changed = std::get_if<SwitchesChanged>(&event))
    {
        m_switches = changed->switches;
    }
    else if (std::holds_alternative<LinkDown>(event))
    {
        // Forgotten: the switches may move while no frame comes.
        m_switches.reset();
    }
    else if (std::holds_alternative<AttitudeReady>(event))
    {
        m_attitude = attitude::AttitudeState::READY;
    }
    else if (const auto *const notReady = std::get_if<AttitudeNotReady>(&event))
    {
        m_attitude = notReady->state;
    }
    else if (const auto *const level = std::get_if<LevelChanged>(&event))
    {
        m_isLevel = level->isLevel;
    }
}

std::optional<ArmingCondition> ArmingConditions::firstMissing() const
{
    if (!m_switches.has_value())
    {
        return ArmingCondition::RADIO;
    }
    if (m_attitude != attitude::AttitudeState::READY)
    {
        return ArmingCondition::ATTITUDE;
    }
    if (!m_switches->isThrottleLow)
    {
        return ArmingCondition::THROTTLE;
    }
    if (!m_isLevel)
    {
        return ArmingCondition::TILT;
    }
    return std::nullopt;
}

attitude::AttitudeState ArmingConditions::attitudeState() const
{
    return m_attitude;
}

} // namespace quadrille::flight
