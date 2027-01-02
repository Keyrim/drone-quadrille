#pragma once

#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_mode.hpp"

#include <string_view>

namespace quadrille::attitude
{
struct AttitudeData;
} // namespace quadrille::attitude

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
 *        and stopped, each with its log; and the mode, which the reference is started in
 * @note It decides nothing: each does what it says, whatever the state of the flight.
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
    FlightActions(diag::Logger &logger, PilotReference &reference, motor::MotorManager &motor);

    /** @brief Nothing special */
    ~FlightActions() = default;

    FlightActions(const FlightActions &) = delete;
    FlightActions(FlightActions &&) = delete;
    FlightActions &operator=(const FlightActions &) = delete;
    FlightActions &operator=(FlightActions &&) = delete;

  public:
    /** @brief Cut the motors, again if they are cut already; no log */
    void cut();

    /**
     * @brief Take the mode of the switch, for the next arming
     * @param mode The mode
     */
    void followMode(FlightMode mode);

    /** @brief Start the reference in the mode, then release the motors, then log it */
    void arm();

    /**
     * @brief Log why a fresh gesture does not arm
     * @param missing The first condition missing
     * @param attitude The attitude that was looked at
     */
    void refuse(ArmingCondition missing, const attitude::AttitudeData &attitude) const;

    /**
     * @brief Cut the motors, then stop the reference, then log why
     * @param what What is no longer as the flight needs it
     * @param state How it is
     */
    void disarm(std::string_view what, std::string_view state);

    /** @return Whether the motors are cut, by whatever cut them */
    [[nodiscard]] bool isCut() const;

    /** @return The mode followed last: once armed, the one of the flight */
    [[nodiscard]] FlightMode mode() const;

  private:
    diag::Logger &m_logger;
    PilotReference &m_reference;
    motor::MotorManager &m_motor;

    FlightMode m_mode{FlightMode::ACRO}; ///< That of the switch, until the drone arms
};

} // namespace quadrille::flight
