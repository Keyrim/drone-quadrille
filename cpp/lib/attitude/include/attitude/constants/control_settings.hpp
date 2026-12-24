#pragma once

#include "imu/models/vector3.hpp"

#include <act_os/clock.hpp>

#include <chrono>

// The settings of RateController and of mix(), for a 5-inch drone. A demand is a share of the most
// that a motor gives. TBD: tuned from the ground; blocked by params.
namespace quadrille::attitude
{

/** @brief The demand of each axis for a rate off by 1 rad/s */
inline constexpr imu::Vector3 PROPORTIONAL_GAINS{.x = 0.0236F, .y = 0.0288F, .z = 0.0692F};

/** @brief What the demand of each axis takes in a second, for a rate off by 1 rad/s */
inline constexpr imu::Vector3 INTEGRAL_GAINS{.x = 0.047F, .y = 0.058F, .z = 0.069F};

/** @brief The demand of each axis against a rate that climbs by 1 rad/s^2 */
inline constexpr imu::Vector3 DERIVATIVE_GAINS{.x = 0.00033F, .y = 0.00040F, .z = 0.0F};

/** @brief The frequency above which the derivative is filtered out, in Hz: it is mostly noise */
inline constexpr float DERIVATIVE_CUTOFF = 80.0F;

/** @brief The most of the integral of each axis, on either side, as a demand */
inline constexpr float MOST_INTEGRAL = 0.15F;

/** @brief The longest span counted between two samples: after a silence of the IMU, nothing says
 *         how the rate went */
inline constexpr act::os::Clock::duration MOST_CONTROL_SPAN{std::chrono::milliseconds{10}};

/** @brief The throttle above which the drone has taken off: until then the ground holds it, and an
 *         integral would make it jump */
inline constexpr float TAKE_OFF_THROTTLE = 0.10F;

/** @brief The least thrust of a motor: it never stops in flight */
inline constexpr float IDLE_THRUST = 0.01F;

/** @brief The most thrust of a motor */
inline constexpr float MOTOR_CAP = 1.0F;

} // namespace quadrille::attitude
