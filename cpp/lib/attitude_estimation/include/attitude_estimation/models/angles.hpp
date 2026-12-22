#pragma once

namespace quadrille::attitude_estimation
{

/**
 * @brief An orientation as a pilot says it, in degrees: for the logs and the ground only
 * @note Near a pitch of 90 degrees up or down, the roll and the heading mean little: a
 *       calculation uses the quaternion.
 */
struct Angles
{
    float roll{0};    ///< From -180 to 180, positive the right side down
    float pitch{0};   ///< From -90 to 90, positive the nose up
    float heading{0}; ///< From 0 to under 360, clockwise seen from above, 0 the nose to the north
};

} // namespace quadrille::attitude_estimation
