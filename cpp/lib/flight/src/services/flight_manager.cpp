#include "flight/services/flight_manager.hpp"

#include "attitude/models/attitude_data.hpp"
#include "attitude/services/attitude_manager.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "diag/services/diag_manager.hpp"
#include "flight/constants/arming_limits.hpp"
#include "flight/models/flight_data.hpp"
#include "flight/services/abs_flight_listener.hpp"
#include "flight/services/flight_transitions.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_mode.hpp"
#include "flight/types/flight_state.hpp"
#include "rc/models/rc_sticks_data.hpp"
#include "rc/models/rc_switches.hpp"
#include "rc/models/rc_switches_data.hpp"
#include "rc/types/rc_state.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <boost/sml.hpp>

#include <array>
#include <cstdint>
#include <optional>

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

    /**
     * @brief The first condition missing among those that a frame and the attitude tell: neither
     *        the radio, which gave the frame, nor the arm switch
     * @param switches The switches of the frame
     * @param attitude The last attitude
     * @return ATTITUDE, THROTTLE or TILT, in this order; empty if none is missing
     */
    std::optional<ArmingCondition> firstMissing(const rc::RcSwitches &switches,
                                                const attitude::AttitudeData &attitude)
    {
        if (attitude.state != attitude::AttitudeState::READY || !attitude.orientation.has_value())
        {
            return ArmingCondition::ATTITUDE;
        }
        if (!switches.isThrottleLow)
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

} // namespace

FlightManager::FlightManager(diag::DiagManager &diag,
                             telemetry::TelemetryNode &parent,
                             attitude::AttitudeManager &attitude,
                             motor::MotorManager &motor,
                             AbsFlightListener &listener)
    : m_logger(diag.createLogger("flight")),
      m_attitude(attitude),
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
    if (data.state != rc::RcState::RECEIVING || !data.switches.has_value())
    {
        takeState(data.state);
    }
    else
    {
        takeFrame(*data.switches);
    }
    // At a change of the link too: no frame comes to tell the ground that a loss has cut.
    m_stateGroup.publish(
        data.time,
        {isArmed() ? 1.0F : 0.0F, m_actions.mode() == FlightMode::ANGLE ? 1.0F : 0.0F});
}

void FlightManager::takeState(rc::RcState state)
{
    if (state == rc::RcState::RECEIVING)
    {
        m_machine.process_event(FlightTransitions::LinkUp{});
        return;
    }
    m_machine.process_event(FlightTransitions::LinkDown{.state = state});
    tell({.state = FlightState::NOT_READY, .missing = ArmingCondition::RADIO});
}

void FlightManager::takeFrame(const rc::RcSwitches &switches)
{
    // Read once: what arms the drone, and what the listener is told, are of the same attitude.
    const attitude::AttitudeData attitude = m_attitude.lastAttitude();
    const std::optional<ArmingCondition> missing = firstMissing(switches, attitude);
    m_machine.process_event(FlightTransitions::SwitchesTaken{.switches = switches,
                                                             .attitude = attitude,
                                                             .missing = missing});
    tell(dataAfter(switches, missing));
}

FlightData FlightManager::dataAfter(const rc::RcSwitches &switches,
                                    std::optional<ArmingCondition> missing) const
{
    if (isArmed())
    {
        return {.state = FlightState::ARMED, .missing = {}};
    }
    if (switches.armed && missing != ArmingCondition::ATTITUDE)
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

bool FlightManager::isArmed() const
{
    return m_machine.is(boost::sml::state<FlightTransitions::Armed>);
}

} // namespace quadrille::flight
