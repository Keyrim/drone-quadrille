#pragma once

#include "attitude/types/attitude_state.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_mode.hpp"

#include <string_view>

namespace quadrille::diag
{
class Logger;
} // namespace quadrille::diag

namespace quadrille::motor
{
class MotorManager;
} // namespace quadrille::motor

namespace quadrille::flight
{

class PilotReference;

/**
 * @brief What the transitions of the arming do: the motors cut and released, the reference started
 *        and stopped, each with its log
 * @note It decides nothing and keeps nothing: each does what it says, whatever the state of the
 *       flight.
 * @note To be called from one thread at a time.
 */
class FlightActions
{
  public:
    /**
     * @brief Constructor
     * @param logger The logs of flight; must outlive the actions
     * @param reference The sticks, to attitude; must outlive the actions
     * @param motor What is cut and released; must outlive the actions
     */
    FlightActions(const diag::Logger &logger,
                  PilotReference &reference,
                  motor::MotorManager &motor);

    /** @brief Nothing special */
    ~FlightActions() = default;

    FlightActions(const FlightActions &) = delete;
    FlightActions(FlightActions &&) = delete;
    FlightActions &operator=(const FlightActions &) = delete;
    FlightActions &operator=(FlightActions &&) = delete;

  public:
    /**
     * @brief Start the reference, then release the motors, then log it
     * @param mode The mode of the flight
     */
    void arm(FlightMode mode);

    /**
     * @brief Log why a fresh gesture does not arm
     * @param missing The first condition missing
     * @param attitude The state of the attitude, for the log
     */
    void refuse(ArmingCondition missing, attitude::AttitudeState attitude) const;

    /**
     * @brief Cut the motors, then stop the reference, then log why
     * @param what What is no longer as the flight needs it
     * @param state How it is
     */
    void disarm(std::string_view what, std::string_view state);

  private:
    const diag::Logger &m_logger;
    PilotReference &m_reference;
    motor::MotorManager &m_motor;
};

} // namespace quadrille::flight
