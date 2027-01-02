#include "flight/services/flight_manager.hpp"

#include "attitude/services/attitude_manager.hpp"
#include "diag/services/diag_manager.hpp"
#include "flight/models/flight_data.hpp"
#include "flight/services/abs_flight_listener.hpp"
#include "flight/services/flight_inbox.hpp"
#include "flight/services/flight_transitions.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_event.hpp"
#include "flight/types/flight_mode.hpp"
#include "flight/types/flight_state.hpp"
#include "rc/models/rc_sticks_data.hpp"
#include "rc/models/rc_switches_data.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>
#include <boost/sml.hpp>

#include <array>
#include <chrono>
#include <optional>
#include <variant>

namespace quadrille::flight
{

namespace
{

    /** @brief The time between two samples of the state while nothing changes */
    constexpr act::os::Clock::duration STATE_PERIOD{
        std::chrono::milliseconds{std::chrono::seconds{1}} / FlightManager::STATE_HZ};

    // Kept by the group, not copied: static.
    constexpr std::array<telemetry::ChannelSpec, 2> STATE_CHANNELS{
        {{.name = "armed", .unit = "", .scale = 1.0F},
         {.name = "angle", .unit = "", .scale = 1.0F}}};

} // namespace

FlightManager::FlightManager(time::Clocks clocks,
                             diag::DiagManager &diag,
                             telemetry::TelemetryNode &parent,
                             attitude::AttitudeManager &attitude,
                             motor::MotorManager &motor,
                             FlightInbox &inbox,
                             AbsFlightListener &listener)
    : m_clocks(clocks),
      m_logger(diag.createLogger("flight")),
      m_inbox(inbox),
      m_listener(listener),
      m_node(parent.createNode("flight")),
      m_stateGroup(m_node.createGroup("state", STATE_HZ, STATE_CHANNELS)),
      m_reference(attitude),
      m_actions(m_logger, m_reference, motor),
      m_machine(m_actions, m_conditions),
      m_publishTimer(clocks.logical,
                     [this](act::timer::Timer::StartId /*start*/) { m_inbox.onPublishDue(); })
{
}

bool FlightManager::init()
{
    if (!m_reference.init())
    {
        return false;
    }
    // Told whatever it is, as nothing was told before; then at each change only.
    m_listener.onFlightData(m_told);
    m_inbox.open();
    m_publishTimer.startPeriodic(STATE_PERIOD);
    return true;
}

void FlightManager::handle(const FlightEvent &event)
{
    m_conditions.take(event);
    std::visit([this](const auto &message) { m_machine.process_event(message); }, event);
    tell();
    publish();
}

void FlightManager::onRcSticks(const rc::RcSticksData &data)
{
    m_reference.take(data.sticks);
}

void FlightManager::onRcSwitches(const rc::RcSwitchesData &data)
{
    m_inbox.onRcSwitches(data);
}

FlightData FlightManager::dataNow() const
{
    if (isArmed())
    {
        return {.state = FlightState::ARMED, .missing = {}};
    }
    std::optional<ArmingCondition> missing = m_conditions.firstMissing();
    if (missing != ArmingCondition::RADIO && missing != ArmingCondition::ATTITUDE &&
        m_machine.is(boost::sml::state<FlightTransitions::SwitchNotSeenOff>))
    {
        // The next frame cannot arm, whatever its throttle and the tilt.
        missing = ArmingCondition::ARM_SWITCH;
    }
    return {.state = missing.has_value() ? FlightState::NOT_READY : FlightState::READY,
            .missing = missing};
}

void FlightManager::tell()
{
    const FlightData data = dataNow();
    if (data != m_told)
    {
        m_told = data;
        m_listener.onFlightData(m_told);
    }
}

void FlightManager::publish()
{
    const bool isAngle = m_reference.mode() == FlightMode::ANGLE;
    m_stateGroup.publish(m_clocks.logical.now(), {isArmed() ? 1.0F : 0.0F, isAngle ? 1.0F : 0.0F});
}

bool FlightManager::isArmed() const
{
    return m_machine.is(boost::sml::state<FlightTransitions::Armed>);
}

} // namespace quadrille::flight
