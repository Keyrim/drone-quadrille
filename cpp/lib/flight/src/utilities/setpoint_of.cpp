#include "flight/utilities/setpoint_of.hpp"

#include "attitude/models/angle_setpoint.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "flight/constants/stick_rates.hpp"
#include "rc/models/rc_sticks.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace quadrille::flight
{

namespace
{

    /** @brief The radians in a degree */
    constexpr float RADIANS = std::numbers::pi_v<float> / 180.0F;

} // namespace

float rateOf(float stick, const StickRates &rates)
{
    const float degrees =
        (rates.centre * stick) + ((rates.most - rates.centre) * stick * std::fabs(stick));
    return degrees * RADIANS;
}

attitude::RateSetpoint setpointOf(const rc::RcSticks &sticks)
{
    // Z is up: a turn to the right, seen from above, is a negative one around it.
    return {.rate = {.x = rateOf(sticks.roll, ROLL_RATES),
                     .y = rateOf(sticks.pitch, PITCH_RATES),
                     .z = -rateOf(sticks.yaw, YAW_RATES)},
            .throttle = sticks.throttle};
}

attitude::AngleSetpoint angleSetpointOf(const rc::RcSticks &sticks)
{
    // In a corner, the two sticks at their ends would lean the drone by 71 degrees.
    const float travel = std::max(1.0F, std::hypot(sticks.roll, sticks.pitch));
    const float angle = MOST_ANGLE * RADIANS / travel;
    return {.aroundX = angle * sticks.roll,
            .aroundY = angle * sticks.pitch,
            .aroundVertical = -rateOf(sticks.yaw, YAW_RATES),
            .throttle = sticks.throttle};
}

} // namespace quadrille::flight
