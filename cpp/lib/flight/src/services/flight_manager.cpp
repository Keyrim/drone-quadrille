#include "flight/services/flight_manager.hpp"

#include "attitude/models/attitude_data.hpp"
#include "attitude/services/attitude_manager.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "diag/services/diag_manager.hpp"
#include "flight/constants/arming_limits.hpp"
#include "flight/models/flight_data.hpp"
#include "flight/services/abs_flight_listener.hpp"
#include "flight/services/flight_inbox.hpp"
#include "flight/services/flight_transitions.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_event.hpp"
#include "flight/types/flight_mode.hpp"
#include "flight/types/flight_state.hpp"
#include "rc/models/rc_sticks_data.hpp"
#include "rc/models/rc_switches.hpp"
#include "rc/models/rc_switches_data.hpp"
#include "rc/types/rc_state.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_os/clock.hpp>
#include <boost/sml.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <optional>
#include <variant>

namespace quadrille::flight
{

namespace
{

    /** @brief The rate of the frames of rc, in Hz */
    constexpr std::uint16_t FRAME_HZ = 143;

    // Kept by the group, not copied: static.
    constexpr std::array<telemetry::ChannelSpec, 2> STATE_CHANNELS{
        {{.name = "armed", .unit = "", .scale = 1.0F},
         {.name = "angle", .unit = "", .scale = 1.0F}}};

    /** @brief The mode that the mode switch asks for */
    FlightMode modeOf(const rc::RcSwitches &switches)
    {
        return switches.angle ? FlightMode::ANGLE : FlightMode::ACRO;
    }

} // namespace

FlightManager::FlightManager(diag::DiagManager &diag,
                             telemetry::TelemetryNode &parent,
                             attitude::AttitudeManager &attitude,
                             motor::MotorManager &motor,
                             FlightInbox &inbox,
                             AbsFlightListener &listener)
    : m_logger(diag.createLogger("flight")),
      m_attitude(attitude),
      m_inbox(inbox),
      m_listener(listener),
      m_node(parent.createNode("flight")),
      m_stateGroup(m_node.createGroup("state", FRAME_HZ, STATE_CHANNELS)),
      m_reference(attitude),
      m_actions(m_logger, m_reference, motor),
      m_machine(m_actions)
{
}

bool FlightManager::init()
{
    m_actions.cut();
    if (!m_reference.init())
    {
        return false;
    }
    m_isReady = true;
    // Told whatever it is, as nothing was told before; then at each change only.
    m_listener.onFlightData(m_told);
    return true;
}

void FlightManager::handle(const FlightEvent &event)
{
    const bool isWakeUp = std::holds_alternative<FlightConditions>(event);
    if (isWakeUp)
    {
        // Before all that is read below: what changes from now on wakes flight again.
        m_inbox.clearWakeUp();
    }
    // The loss before the attitude. The other way round, one that comes between the two would be
    // taken with the attitude READY of before it, by an event that arms, and forgotten.
    const bool wasAttitudeLost = m_inbox.takeAttitudeLoss();
    // Read once: what arms the drone, and what the listener is told, are of the same attitude.
    const attitude::AttitudeData attitude = m_attitude.lastAttitude();
    std::visit([&](const auto &message) { take(message, attitude, wasAttitudeLost); }, event);
    m_inbox.setArmed(isArmed());
    tell(dataAfter(attitude));

    const Shown shown = shownNow();
    if (!shown.isArmed && m_switches.has_value())
    {
        // The event that disarms may have a mode moved in flight, which the table does not follow.
        // The frames to come that say the same post nothing, and must show it.
        m_actions.followMode(modeOf(*m_switches));
    }
    m_shown.store(shownNow());
    if (!isWakeUp)
    {
        // At a change of the link too: no frame comes to tell the ground that a loss has cut.
        publish(std::visit([](const auto &message) { return message.time; }, event), shown);
    }
}

void FlightManager::onRcSticks(const rc::RcSticksData &data)
{
    m_reference.take(data.sticks);
}

void FlightManager::onRcSwitches(const rc::RcSwitchesData &data)
{
    if (!m_isReady)
    {
        return;
    }
    if (!m_inbox.onRcSwitches(data))
    {
        // No event will do it: a sample a frame, whether it changed something or not.
        publish(data.time, m_shown.load());
    }
}

void FlightManager::take(const FlightSwitches &changed,
                         const attitude::AttitudeData &attitude,
                         bool wasAttitudeLost)
{
    m_switches = changed.switches;
    m_machine.process_event(FlightTransitions::SwitchesTaken{.switches = changed.switches,
                                                             .attitude = attitude,
                                                             .missing = firstMissing(attitude),
                                                             .wasAttitudeLost = wasAttitudeLost});
}

void FlightManager::take(const FlightLink &link,
                         const attitude::AttitudeData & /*attitude*/,
                         bool /*wasAttitudeLost*/)
{
    m_switches.reset();
    if (link.state == rc::RcState::RECEIVING)
    {
        // Of a drone that is disarmed: the loss of the link, always told before, has cut.
        m_machine.process_event(FlightTransitions::LinkUp{});
        return;
    }
    m_machine.process_event(FlightTransitions::LinkDown{.state = link.state});
}

void FlightManager::take(const FlightConditions & /*wakeUp*/,
                         const attitude::AttitudeData &attitude,
                         bool wasAttitudeLost)
{
    m_machine.process_event(FlightTransitions::ConditionsTaken{.attitude = attitude,
                                                               .wasAttitudeLost = wasAttitudeLost});
}

std::optional<ArmingCondition> FlightManager::firstMissing(
    const attitude::AttitudeData &attitude) const
{
    if (!m_switches.has_value())
    {
        return ArmingCondition::RADIO;
    }
    if (attitude.state != attitude::AttitudeState::READY || !attitude.orientation.has_value())
    {
        return ArmingCondition::ATTITUDE;
    }
    if (!m_switches->isThrottleLow)
    {
        return ArmingCondition::THROTTLE;
    }
    // Under the limit, and not "at or above" it refused: what is not a number is not under.
    const bool isLevel = attitude::tiltOf(*attitude.orientation) < ARMING_TILT_LIMIT;
    if (!isLevel)
    {
        return ArmingCondition::TILT;
    }
    return std::nullopt;
}

FlightData FlightManager::dataAfter(const attitude::AttitudeData &attitude) const
{
    if (isArmed())
    {
        return {.state = FlightState::ARMED, .missing = {}};
    }
    std::optional<ArmingCondition> missing = firstMissing(attitude);
    if (m_switches.has_value() && m_switches->armed && missing != ArmingCondition::ATTITUDE)
    {
        // The next frame cannot arm, whatever its throttle and the tilt.
        missing = ArmingCondition::ARM_SWITCH;
    }
    return {.state = missing.has_value() ? FlightState::NOT_READY : FlightState::READY,
            .missing = missing};
}

void FlightManager::tell(const FlightData &data)
{
    if (data != m_told)
    {
        m_told = data;
        m_listener.onFlightData(m_told);
    }
}

void FlightManager::publish(act::os::Clock::time_point time, Shown shown)
{
    m_stateGroup.publish(time, {shown.isArmed ? 1.0F : 0.0F, shown.isAngle ? 1.0F : 0.0F});
}

bool FlightManager::isArmed() const
{
    return m_machine.is(boost::sml::state<FlightTransitions::Armed>);
}

FlightManager::Shown FlightManager::shownNow() const
{
    return {.isArmed = isArmed(), .isAngle = m_actions.mode() == FlightMode::ANGLE};
}

} // namespace quadrille::flight
