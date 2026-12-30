#pragma once

#include "attitude/models/control_terms.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "imu/models/vector3.hpp"
#include "motor/models/motor_spin.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <act_foundation/services/abs_service.hpp>
#include <act_os/clock.hpp>

#include <optional>

namespace quadrille::attitude
{

/**
 * @brief The control of the angular rates: from the rate wanted and the rate measured, the thrust
 *        of each motor, by a PID on each axis, then mix()
 * @note No clock, no log and no thread: it is given each sample with its time. Its settings are in
 *       control_settings.hpp.
 */
class RateController : public act::foundation::AbsService
{
  public:
    /**
     * @brief Constructor
     * @param spin The way that the motors turn
     */
    explicit RateController(motor::MotorSpin spin);

    /** @brief Nothing special */
    ~RateController() override = default;

  public:
    /**
     * @brief Start on the ground, as reset()
     * @return true
     */
    bool init() override;

    /** @brief Forget the flight: no integral, no derivative, no sample before, on the ground */
    void reset();

    /**
     * @brief Take a sample, and get the thrusts that bring the drone to the rate wanted
     *
     * The derivative is that of the rate measured, so that a jump of the setpoint adds none. The
     * integral starts at the first sample whose throttle is above TAKE_OFF_THROTTLE, and goes on
     * until reset(), whatever the throttle is, but while the drone may be landed. It takes nothing
     * while the demand before did not fit in the thrusts (MixResult::isReduced), and the less the
     * faster the setpoint moves. It holds a torque of the room: it turns back what the drone yaws,
     * always.
     *
     * @pre The rate measured is finite: AttitudeEstimator refuses the samples that are not.
     * @param setpoint What is asked; one that is not finite is taken as RateSetpoint{}
     * @param rate The angular rate measured, in rad/s, in the axes of the drone
     * @param time The time of the sample. The span since the one before is counted for
     *        MOST_CONTROL_SPAN at most, and for nothing when it is not later: the integral and the
     *        derivative then stay as they are
     * @param mayBeLanded Whether the drone may be on the ground, where it cannot turn as asked: the
     *        integral takes nothing of this sample, and goes back to 0 at LANDED_FADE
     * @return The thrusts, each from IDLE_THRUST to MOTOR_CAP
     */
    [[nodiscard]] motor::MotorThrusts update(const RateSetpoint &setpoint,
                                             const imu::Vector3 &rate,
                                             act::os::Clock::time_point time,
                                             bool mayBeLanded = false);

    /** @return Whether the throttle was above TAKE_OFF_THROTTLE once since reset(): until then, the
     *          drone is on the ground, whatever the thrusts are */
    [[nodiscard]] bool hasTakenOff() const;

    /** @return The terms of the demand of the last sample; all 0 after reset() */
    [[nodiscard]] const ControlTerms &terms() const;

  private:
    /** @brief What is kept from a sample to the next; by default, on the ground, before the first
     */
    struct Memory
    {
        imu::Vector3 integral;   ///< Of the gap to the rate wanted, as a demand
        imu::Vector3 derivative; ///< Of the rate measured, filtered, in rad/s^2
        imu::Vector3 rate;       ///< The rate of the sample before
        imu::Vector3 setpoint;   ///< The rate wanted, filtered; the first one whole
        ControlTerms terms;      ///< Those of the demand made
        /** @brief The time of the sample before, none before the first */
        std::optional<act::os::Clock::time_point> time;
        bool hasTakenOff{false}; ///< The throttle was above TAKE_OFF_THROTTLE once
        bool wasReduced{false};  ///< The demand before did not fit
    };

    motor::MotorSpin m_motorSpin;
    Memory m_memory;
};

} // namespace quadrille::attitude
