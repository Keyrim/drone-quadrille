#pragma once

namespace quadrille::attitude
{

/** @brief What is asked of the control of the angles; by default, to be level, with no yaw and no
 *         throttle
 *  @note The two angles are those of a drone turned from the level around Y, then around its own X,
 *        as the pitch and the roll of Angles. */
struct AngleSetpoint
{
    float aroundX{0};        ///< The angle wanted, in rad: positive, the right side down
    float aroundY{0};        ///< The angle wanted, in rad: positive, the nose down
    float aroundVertical{0}; ///< The yaw rate wanted, in rad/s: positive, the nose to the left
    float throttle{0};       ///< The thrust wanted of each motor before any turn, from 0 to 1
};

} // namespace quadrille::attitude
