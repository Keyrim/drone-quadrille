#include "flight/services/flight_manager.hpp"

#include "attitude/models/attitude_data.hpp"
#include "attitude/models/setpoint.hpp"
#include "attitude/services/attitude_manager.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "diag/services/diag_manager.hpp"
#include "flight/constants/arming_limits.hpp"
#include "flight/utilities/setpoint_of.hpp"
#include "motor/services/motor_manager.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/models/rc_data.hpp"
#include "rc/types/rc_state.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <array>
#include <cstdint>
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

} // namespace

FlightManager::FlightManager(diag::DiagManager &diag,
                             telemetry::TelemetryNode &parent,
                             attitude::AttitudeManager &attitude,
                             motor::MotorManager &motor)
    : m_logger(diag.createLogger("flight")),
      m_attitude(attitude),
      m_motor(motor),
      m_node(parent.createNode("flight")),
      m_stateGroup(m_node.createGroup("state", FRAME_HZ, STATE_CHANNELS))
{
}

bool FlightManager::init()
{
    m_motor.cut();
    m_isReady = true;
    return true;
}

void FlightManager::onRcData(const rc::RcData &data)
{
    if (!m_isReady)
    {
        return;
    }
    if (data.state != rc::RcState::RECEIVING || !data.commands.has_value())
    {
        takeState(data.state);
    }
    else
    {
        takeFrame(*data.commands);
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
    }
}

void FlightManager::takeFrame(const rc::RcCommands &commands)
{
    const bool wasSwitchOff = std::exchange(m_wasSwitchOff, !commands.armed);
    if (m_isArmed)
    {
        fly(commands);
        return;
    }
    // The mode follows its switch up to the frame that arms, and no further.
    m_isAngle = commands.angle;
    if (commands.armed && wasSwitchOff && canArm(commands))
    {
        arm(commands);
    }
    else
    {
        // Again at each frame: whatever released them, the motors turn only once armed here.
        m_motor.cut();
    }
}

bool FlightManager::canArm(const rc::RcCommands &commands) const
{
    const attitude::AttitudeData attitude = m_attitude.lastAttitude();
    if (attitude.state != attitude::AttitudeState::READY || !attitude.orientation.has_value())
    {
        m_logger.warning() << "not armed: the attitude is "
                           << attitude::attitudeStateName(attitude.state);
        return false;
    }
    // Under the limits, and not "at or above" them refused: what is not a number is not under.
    const bool isThrottleLow = commands.throttle < ARMING_THROTTLE_LIMIT;
    if (!isThrottleLow)
    {
        m_logger.warning() << "not armed: the throttle is " << commands.throttle << ", not under "
                           << ARMING_THROTTLE_LIMIT;
        return false;
    }
    const float tilt = attitude::tiltOf(*attitude.orientation);
    const bool isLevel = tilt < ARMING_TILT_LIMIT;
    if (!isLevel)
    {
        m_logger.warning() << "not armed: the tilt is " << tilt << " degrees, not under "
                           << ARMING_TILT_LIMIT;
        return false;
    }
    return true;
}

void FlightManager::arm(const rc::RcCommands &commands)
{
    // The setpoint first: the loop of attitude, in its own thread, reads the cut before the
    // setpoint, so that the first thrusts are never those of the flight before.
    m_attitude.setSetpoint(setpointInMode(commands));
    m_motor.release();
    m_isArmed = true;
    m_logger.info() << "armed in " << (m_isAngle ? "angle" : "acro");
}

void FlightManager::fly(const rc::RcCommands &commands)
{
    if (!commands.armed)
    {
        disarm("the arm switch", "off");
        return;
    }
    if (m_motor.isCut())
    {
        disarm("motor", "cut by something else");
        return;
    }
    const attitude::AttitudeState state = m_attitude.lastAttitude().state;
    if (state != attitude::AttitudeState::READY)
    {
        disarm("the attitude", attitude::attitudeStateName(state));
        return;
    }
    m_attitude.setSetpoint(setpointInMode(commands));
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

attitude::Setpoint FlightManager::setpointInMode(const rc::RcCommands &commands) const
{
    if (m_isAngle)
    {
        return angleSetpointOf(commands);
    }
    return setpointOf(commands);
}

} // namespace quadrille::flight
