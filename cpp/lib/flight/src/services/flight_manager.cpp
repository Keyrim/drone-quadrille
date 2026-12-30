#include "flight/services/flight_manager.hpp"

#include "attitude/models/attitude_data.hpp"
#include "attitude/models/setpoint.hpp"
#include "attitude/services/attitude_manager.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "diag/services/diag_manager.hpp"
#include "flight/constants/arming_limits.hpp"
#include "flight/models/flight_data.hpp"
#include "flight/services/abs_flight_listener.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_state.hpp"
#include "flight/utilities/setpoint_of.hpp"
#include "motor/services/motor_manager.hpp"
#include "rc/models/rc_sticks_data.hpp"
#include "rc/models/rc_switches.hpp"
#include "rc/models/rc_switches_data.hpp"
#include "rc/types/rc_state.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>
#include <utility>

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
      m_motor(motor),
      m_listener(listener),
      m_node(parent.createNode("flight")),
      m_stateGroup(m_node.createGroup("state", FRAME_HZ, STATE_CHANNELS))
{
}

bool FlightManager::init()
{
    m_motor.cut();
    m_isReady = true;
    // Told whatever it is, as nothing was told before; then at each change only.
    m_listener.onFlightData(m_told);
    return true;
}

void FlightManager::onRcSticks(const rc::RcSticksData &data)
{
    m_sticks = data.sticks;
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
    m_stateGroup.publish(data.time, {m_isArmed ? 1.0F : 0.0F, m_isAngle ? 1.0F : 0.0F});
}

void FlightManager::takeState(rc::RcState state)
{
    // The switch may have moved while no frame came: the gesture starts again.
    m_wasSwitchOff = false;
    if (state != rc::RcState::RECEIVING)
    {
        disarm("the radio", rc::rcStateName(state));
        tell({.state = FlightState::NOT_READY, .missing = ArmingCondition::RADIO});
    }
}

void FlightManager::takeFrame(const rc::RcSwitches &switches)
{
    const bool wasSwitchOff = std::exchange(m_wasSwitchOff, !switches.armed);
    // Read once: what arms the drone, and what the listener is told, are of the same attitude.
    const attitude::AttitudeData attitude = m_attitude.lastAttitude();
    if (m_isArmed)
    {
        fly(switches, attitude.state);
    }
    else
    {
        // The mode follows its switch up to the frame that arms, and no further.
        m_isAngle = switches.angle;
        const bool isGesture = switches.armed && wasSwitchOff;
        if (isGesture && canArm(switches, attitude))
        {
            arm();
        }
        else
        {
            // Again at each frame: whatever released them, the motors turn only once armed here.
            m_motor.cut();
        }
    }
    tell(dataAfter(switches, attitude));
}

bool FlightManager::canArm(const rc::RcSwitches &switches,
                           const attitude::AttitudeData &attitude) const
{
    const std::optional<ArmingCondition> missing = firstMissing(switches, attitude);
    if (!missing.has_value())
    {
        return true;
    }
    if (*missing == ArmingCondition::THROTTLE)
    {
        m_logger.warning() << "not armed: the throttle is not low";
    }
    else if (*missing == ArmingCondition::TILT && attitude.orientation.has_value())
    {
        m_logger.warning() << "not armed: the tilt is " << attitude::tiltOf(*attitude.orientation)
                           << " degrees, not under " << ARMING_TILT_LIMIT;
    }
    else
    {
        m_logger.warning() << "not armed: the attitude is "
                           << attitude::attitudeStateName(attitude.state);
    }
    return false;
}

FlightData FlightManager::dataAfter(const rc::RcSwitches &switches,
                                    const attitude::AttitudeData &attitude) const
{
    if (m_isArmed)
    {
        return {.state = FlightState::ARMED, .missing = {}};
    }
    std::optional<ArmingCondition> missing = firstMissing(switches, attitude);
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

void FlightManager::arm()
{
    // The setpoint first: the loop of attitude, in its own thread, reads the cut before the
    // setpoint, so that the first thrusts are never those of the flight before.
    m_attitude.setSetpoint(setpointInMode());
    m_motor.release();
    m_isArmed = true;
    m_logger.info() << "armed in " << (m_isAngle ? "angle" : "acro");
}

void FlightManager::fly(const rc::RcSwitches &switches, attitude::AttitudeState attitude)
{
    if (!switches.armed)
    {
        disarm("the arm switch", "off");
        return;
    }
    if (m_motor.isCut())
    {
        disarm("motor", "cut by something else");
        return;
    }
    if (attitude != attitude::AttitudeState::READY)
    {
        disarm("the attitude", attitude::attitudeStateName(attitude));
        return;
    }
    m_attitude.setSetpoint(setpointInMode());
}

void FlightManager::disarm(std::string_view what, std::string_view state)
{
    // Before the log, which would delay it.
    m_motor.cut();
    if (std::exchange(m_isArmed, false))
    {
        m_logger.info() << "disarmed: " << what << " is " << state;
    }
}

attitude::Setpoint FlightManager::setpointInMode() const
{
    if (m_isAngle)
    {
        return angleSetpointOf(m_sticks);
    }
    return setpointOf(m_sticks);
}

} // namespace quadrille::flight
