#include "attitude/utilities/angles_of.hpp"

#include "attitude/models/angles.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/utilities/rotations.hpp"
#include "imu/models/vector3.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace quadrille::attitude
{

namespace
{

    /** @brief The degrees in a radian */
    constexpr float DEGREES = 180.0F / std::numbers::pi_v<float>;

    /** @brief A whole turn, in degrees */
    constexpr float WHOLE_TURN = 360.0F;

} // namespace

Angles anglesOf(const Quaternion &orientation)
{
    // The axes of the drone, seen in the room: X to the east, Y to the north, Z up.
    const imu::Vector3 nose = rotate(orientation, {.x = 1.0F, .y = 0.0F, .z = 0.0F});
    const imu::Vector3 left = rotate(orientation, {.x = 0.0F, .y = 1.0F, .z = 0.0F});
    const imu::Vector3 up = rotate(orientation, {.x = 0.0F, .y = 0.0F, .z = 1.0F});

    float heading = std::atan2(nose.x, nose.y) * DEGREES;
    if (heading < 0.0F)
    {
        heading += WHOLE_TURN;
        // A hair to the left of the north, the sum rounds to a whole turn.
        if (heading >= WHOLE_TURN)
        {
            heading = 0.0F;
        }
    }
    // Rounding may take the nose a hair past the vertical.
    return {.roll = std::atan2(left.z, up.z) * DEGREES,
            .pitch = std::asin(std::clamp(nose.z, -1.0F, 1.0F)) * DEGREES,
            .heading = heading};
}

float tiltOf(const Quaternion &orientation)
{
    const imu::Vector3 up = rotate(orientation, {.x = 0.0F, .y = 0.0F, .z = 1.0F});
    // Not the arc cosine of its height alone, which rounds off a small tilt.
    return std::atan2(std::hypot(up.x, up.y), up.z) * DEGREES;
}

} // namespace quadrille::attitude
