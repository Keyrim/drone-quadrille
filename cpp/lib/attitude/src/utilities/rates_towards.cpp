#include "attitude/utilities/rates_towards.hpp"

#include "attitude/constants/control_settings.hpp"
#include "attitude/models/angle_setpoint.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "attitude/utilities/rotations.hpp"
#include "imu/models/vector3.hpp"
#include "imu/utilities/vector3_math.hpp"

#include <algorithm>
#include <cmath>

namespace quadrille::attitude
{

namespace
{

    using imu::Vector3;

    constexpr Vector3 X{.x = 1.0F, .y = 0.0F, .z = 0.0F};
    constexpr Vector3 Z{.x = 0.0F, .y = 0.0F, .z = 1.0F};

    /** @brief The sine of a gap under which its axis is only rounding */
    constexpr float LEAST_SINE = 1e-6F;

    bool isFinite(const AngleSetpoint &setpoint)
    {
        return std::isfinite(setpoint.aroundX) && std::isfinite(setpoint.aroundY) &&
               std::isfinite(setpoint.aroundVertical) && std::isfinite(setpoint.throttle);
    }

    /** @brief Up, in the axes of a drone that leans as asked */
    Vector3 upAsked(const AngleSetpoint &setpoint)
    {
        return {.x = -std::sin(setpoint.aroundY),
                .y = std::cos(setpoint.aroundY) * std::sin(setpoint.aroundX),
                .z = std::cos(setpoint.aroundY) * std::cos(setpoint.aroundX)};
    }

    /** @brief The rate that turns the drone, by the shortest way, until it sees up where it is
     *         wanted */
    Vector3 levellingRate(const Vector3 &wanted, const Vector3 &up)
    {
        const Vector3 axis = cross(wanted, up); // as long as the sine of the gap
        const float sine = norm(axis);
        const float cosine = dot(wanted, up);
        if (sine < LEAST_SINE)
        {
            // Nothing to turn; or a half-turn, which every axis makes in the same time.
            return addScaled({}, cosine > 0.0F ? 0.0F : MOST_LEVELLING_RATE, X);
        }
        const float rate = std::min(ANGLE_GAIN * std::atan2(sine, cosine), MOST_LEVELLING_RATE);
        return addScaled({}, rate / sine, axis);
    }

} // namespace

RateSetpoint ratesTowards(const AngleSetpoint &setpoint,
                          const Quaternion &orientation,
                          bool hasTakenOff)
{
    if (!isFinite(setpoint))
    {
        return {};
    }
    if (!hasTakenOff)
    {
        return {.rate = addScaled({}, setpoint.aroundVertical, Z), .throttle = setpoint.throttle};
    }
    const Vector3 up = rotate(inverse(orientation), Z);
    return {.rate = addScaled(levellingRate(upAsked(setpoint), up), setpoint.aroundVertical, up),
            .throttle = setpoint.throttle};
}

} // namespace quadrille::attitude
