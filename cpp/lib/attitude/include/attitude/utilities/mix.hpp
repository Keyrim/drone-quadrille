#pragma once

#include "imu/models/vector3.hpp"
#include "motor/models/motor_spin.hpp"
#include "motor/models/motor_thrusts.hpp"

namespace quadrille::attitude
{

/** @brief What mix() makes of a throttle and a demand */
struct MixResult
{
    motor::MotorThrusts thrusts; ///< Each from IDLE_THRUST to MOTOR_CAP
    bool isReduced{false};       ///< The demand did not fit: the thrusts give a part of it only
};

/**
 * @brief Share a throttle and a demand between the four motors
 *
 * A demand that does not fit between IDLE_THRUST and MOTOR_CAP is reduced: around Z first, then
 * around X and Y together, which keep their ratio. Then the four thrusts move up or down together
 * to fit: the drone turns as asked with no throttle, or with all of it. The demand around Z moves
 * them by YAW_ROOM at most: beyond, it is held within what the throttle leaves.
 *
 * @pre The throttle and the demand are finite.
 * @param throttle The thrust of each motor before any turn, from 0 to 1
 * @param demand What each motor adds or takes off to turn the drone around X, Y and Z, in its axes
 * @param spin The way that the motors turn: with the other one, the drone turns around Z away from
 *        the demand
 * @return The thrusts, and whether the demand was reduced
 */
[[nodiscard]] MixResult mix(float throttle, const imu::Vector3 &demand, motor::MotorSpin spin);

} // namespace quadrille::attitude
