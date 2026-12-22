#pragma once

#include "attitude_estimation/models/quaternion.hpp"
#include "imu/models/vector3.hpp"

namespace quadrille::attitude_estimation
{

/**
 * @brief Get the turn made of two turns
 * @param a The turn made last
 * @param b The turn made first
 * @return The turn b, then a
 */
[[nodiscard]] Quaternion product(const Quaternion &a, const Quaternion &b);

/**
 * @brief Get the turn that undoes a turn
 * @param turn The turn, of norm 1
 * @return Its inverse
 */
[[nodiscard]] Quaternion inverse(const Quaternion &turn);

/**
 * @brief Bring a quaternion back to a norm of 1, which the calculations move away from
 * @param quaternion The quaternion, not zero
 * @return The same turn, of norm 1
 */
[[nodiscard]] Quaternion normalized(const Quaternion &quaternion);

/**
 * @brief Turn a vector
 * @param turn The turn, of norm 1
 * @param vector The vector
 * @return The vector turned; by an orientation, from the axes of the drone to those of the room
 */
[[nodiscard]] imu::Vector3 rotate(const Quaternion &turn, const imu::Vector3 &vector);

/**
 * @brief Get a turn from its axis and its angle
 * @param rotation Its axis, times its angle in radians; zero for no turn
 * @return The turn, exact at any angle
 */
[[nodiscard]] Quaternion fromRotation(const imu::Vector3 &rotation);

/**
 * @brief Get an orientation from where up and the north are, seen by the drone
 * @param up Up, in the axes of the drone, of norm 1
 * @param north The north, in the axes of the drone, of norm 1, square to up
 * @return The orientation
 */
[[nodiscard]] Quaternion fromUpAndNorth(const imu::Vector3 &up, const imu::Vector3 &north);

} // namespace quadrille::attitude_estimation
