#include "flight/utilities/setpoint_of.hpp"

#include "attitude/models/rate_setpoint.hpp"
#include "flight/constants/stick_rates.hpp"
#include "rc/models/rc_commands.hpp"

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

attitude::RateSetpoint setpointOf(const rc::RcCommands &commands)
{
    // Z is up: a turn to the right, seen from above, is a negative one around it.
    return {.rate = {.x = rateOf(commands.roll, ROLL_RATES),
                     .y = rateOf(commands.pitch, PITCH_RATES),
                     .z = -rateOf(commands.yaw, YAW_RATES)},
            .throttle = commands.throttle};
}

} // namespace quadrille::flight
