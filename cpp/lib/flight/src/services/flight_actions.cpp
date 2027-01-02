#include "flight/services/flight_actions.hpp"

#include "attitude/types/attitude_state.hpp"
#include "diag/services/logger.hpp"
#include "flight/services/pilot_reference.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_mode.hpp"
#include "motor/services/motor_manager.hpp"

#include <string_view>

namespace quadrille::flight
{

FlightActions::FlightActions(const diag::Logger &logger,
                             PilotReference &reference,
                             motor::MotorManager &motor)
    : m_logger(logger),
      m_reference(reference),
      m_motor(motor)
{
}

void FlightActions::arm(FlightMode mode)
{
    // The setpoint first: given before the release, it is the one of the first thrusts
    // (AttitudeManager::setSetpoint()).
    m_reference.start(mode);
    m_motor.release();
    m_logger.info() << "armed in " << (mode == FlightMode::ANGLE ? "angle" : "acro");
}

void FlightActions::refuse(ArmingCondition missing, attitude::AttitudeState attitude) const
{
    switch (missing)
    {
        case ArmingCondition::RADIO:
            m_logger.warning() << "not armed: the radio is lost";
            break;
        case ArmingCondition::ATTITUDE:
            m_logger.warning() << "not armed: the attitude is "
                               << attitude::attitudeStateName(attitude);
            break;
        case ArmingCondition::ARM_SWITCH:
            m_logger.warning() << "not armed: the arm switch was not off";
            break;
        case ArmingCondition::THROTTLE:
            m_logger.warning() << "not armed: the throttle is not low";
            break;
        case ArmingCondition::TILT:
            m_logger.warning() << "not armed: the drone is not level";
            break;
    }
}

void FlightActions::disarm(std::string_view what, std::string_view state)
{
    // Before the rest, which would delay it.
    m_motor.cut();
    m_reference.stop();
    m_logger.info() << "disarmed: " << what << " is " << state;
}

} // namespace quadrille::flight
