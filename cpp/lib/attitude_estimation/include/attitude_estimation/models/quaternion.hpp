#pragma once

namespace quadrille::attitude_estimation
{

/**
 * @brief A turn, as a quaternion of norm 1
 * @note By default, no turn. An orientation is the turn that takes a vector from the axes of the
 *       drone to those of the room (docs/architecture/components/imu.md).
 */
struct Quaternion
{
    float w{1}; ///< Its real part: the cosine of half the angle
    float x{0}; ///< Along X, the axis of the turn times the sine of half the angle
    float y{0}; ///< The same along Y
    float z{0}; ///< The same along Z
};

} // namespace quadrille::attitude_estimation
