#include "flight/services/flight_actions.hpp"

#include "attitude/models/attitude_data.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "diag/services/logger.hpp"
#include "flight/constants/arming_limits.hpp"
#include "flight/services/pilot_reference.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_mode.hpp"
#include "motor/services/motor_manager.hpp"

#include <string_view>

namespace quadrille::flight
{

FlightActions::FlightActions(diag::Logger &logger,
                             PilotReference &reference,
                             motor::MotorManager &motor)
    : m_logger(logger),
      m_reference(reference),
      m_motor(motor)
{
}

void FlightActions::cut()
{
    m_motor.cut();
}

void FlightActions::followMode(FlightMode mode)
{
    m_mode = mode;
}

void FlightActions::arm()
{
    // The setpoint first: the loop of attitude, in its own thread, reads the cut before the
    // setpoint, so that the first thrusts are never those of the flight before.
    m_reference.start(m_mode);
    m_motor.release();
    m_logger.info() << "armed in " << (m_mode == FlightMode::ANGLE ? "angle" : "acro");
}

void FlightActions::refuse(ArmingCondition missing, const attitude::AttitudeData &attitude) const
{
    if (missing == ArmingCondition::THROTTLE)
    {
        m_logger.warning() << "not armed: the throttle is not low";
    }
    else if (missing == ArmingCondition::TILT && attitude.orientation.has_value())
    {
        m_logger.warning() << "not armed: the tilt is " << attitude::tiltOf(*attitude.orientation)
                           << " degrees, not under " << ARMING_TILT_LIMIT;
    }
    else
    {
        m_logger.warning() << "not armed: the attitude is "
                           << attitude::attitudeStateName(attitude.state);
    }
}

void FlightActions::disarm(std::string_view what, std::string_view state)
{
    // Before the rest, which would delay it.
    m_motor.cut();
    m_reference.stop();
    m_logger.info() << "disarmed: " << what << " is " << state;
}

bool FlightActions::isCut() const
{
    return m_motor.isCut();
}

FlightMode FlightActions::mode() const
{
    return m_mode;
}

} // namespace quadrille::flight
