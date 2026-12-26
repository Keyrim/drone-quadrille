#pragma once

#include "imu/models/vector3.hpp"

#include <act_os/clock.hpp>

#include <chrono>
#include <numbers>

// The settings of ratesTowards(), of RateController and of mix(), for a 5-inch drone. A demand is a
// share of the most that a motor gives. TBD: tuned from the ground; blocked by params.
namespace quadrille::attitude
{

/** @brief The rate asked for a lean off by 1 rad, in rad/s */
inline constexpr float ANGLE_GAIN = 8.0F;

/** @brief The largest rate asked to bring the drone to a lean, in rad/s: 400 deg/s */
inline constexpr float MOST_LEVELLING_RATE = 400.0F * std::numbers::pi_v<float> / 180.0F;

/** @brief The demand of each axis for a rate off by 1 rad/s */
inline constexpr imu::Vector3 PROPORTIONAL_GAINS{.x = 0.0236F, .y = 0.0288F, .z = 0.12F};

/** @brief What the demand of each axis takes in a second, for a rate off by 1 rad/s and a setpoint
 *         that does not move */
inline constexpr imu::Vector3 INTEGRAL_GAINS{.x = 0.141F, .y = 0.174F, .z = 0.207F};

/** @brief The frequency above which the moves of the setpoint are filtered out, in Hz, to tell a
 *         fast one: the setpoint is then away from what is filtered */
inline constexpr float SETPOINT_CUTOFF = 7.0F;

/** @brief How far from the setpoint filtered it is in a fast move, in rad/s: the integral, which
 *         takes less the farther it is, takes nothing from there on */
inline constexpr float FAST_MOVE = 0.7F;

/** @brief The demand of each axis against a rate that climbs by 1 rad/s^2 */
inline constexpr imu::Vector3 DERIVATIVE_GAINS{.x = 0.00033F, .y = 0.00040F, .z = 0.0F};

/** @brief The frequency above which the derivative is filtered out, in Hz: it is mostly noise */
inline constexpr float DERIVATIVE_CUTOFF = 80.0F;

/** @brief The demand of each axis for 1 (rad/s)^2 around the two others: the torque that keeps a
 * drone turning around both at once from turning around it too. The difference of the two other
 *         inertias over the torque of a demand of 1, those of the simulated drone */
inline constexpr imu::Vector3 SPIN_GAINS{.x = 3.67e-4F, .y = -4.72e-4F, .z = 6.41e-4F};

/** @brief The most of the integral of each axis, on either side, as a demand */
inline constexpr float MOST_INTEGRAL = 0.15F;

/** @brief The longest span counted between two samples: after a silence of the IMU, nothing says
 *         how the rate went */
inline constexpr act::os::Clock::duration MOST_CONTROL_SPAN{std::chrono::milliseconds{10}};

/** @brief The throttle above which the drone has taken off: until then the ground holds it, and an
 *         integral would make it jump */
inline constexpr float TAKE_OFF_THROTTLE = 0.10F;

/** @brief The time constant at which the integral goes back to 0 for a drone that may be landed, in
 *         seconds: short enough for the motors to idle soon after a landing, long enough for a
 *         throttle down for a moment in flight to change little */
inline constexpr float LANDED_FADE = 0.5F;

/** @brief The demand around Z that is always given, when the thrusts can: it may move the throttle.
 *         More is given only when the throttle leaves the room for it, as a yaw takes much thrust
 *         for a small torque: it would lift the drone */
inline constexpr float YAW_ROOM = 0.15F;

/** @brief The least thrust of a motor: it never stops in flight */
inline constexpr float IDLE_THRUST = 0.01F;

/** @brief The most thrust of a motor */
inline constexpr float MOTOR_CAP = 1.0F;

} // namespace quadrille::attitude
