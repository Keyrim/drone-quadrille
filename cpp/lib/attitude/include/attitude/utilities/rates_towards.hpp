#pragma once

#include "attitude/models/angle_setpoint.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/models/rate_setpoint.hpp"

namespace quadrille::attitude
{

/**
 * @brief Get the rates that bring the drone to the angles asked
 *
 * Up as the drone sees it is brought to up as it should see it, by the shortest turn between the
 * two: the heading does not count. The rate is ANGLE_GAIN times what is left to turn, held within
 * MOST_LEVELLING_RATE. The yaw is added around the vertical, so that it does not move the lean.
 *
 * On the ground, the drone cannot turn: until it has taken off, only the yaw is asked, around its
 * own axis, or the motors would push against a slope.
 *
 * @param setpoint The angles asked; with a value that is not finite, nothing is asked
 * @param orientation The orientation of the drone, of norm 1
 * @param hasTakenOff Whether the drone has taken off, as RateController has it
 * @return The rates, in the axes of the drone, and the throttle of the setpoint
 */
[[nodiscard]] RateSetpoint ratesTowards(const AngleSetpoint &setpoint,
                                        const Quaternion &orientation,
                                        bool hasTakenOff);

} // namespace quadrille::attitude
