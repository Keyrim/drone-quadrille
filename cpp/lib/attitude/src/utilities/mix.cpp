#include "attitude/utilities/mix.hpp"

#include "attitude/constants/control_settings.hpp"
#include "imu/models/vector3.hpp"
#include "motor/models/motor_spin.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <algorithm>
#include <cmath>

namespace quadrille::attitude
{

MixResult mix(float throttle, const imu::Vector3 &demand, motor::MotorSpin spin)
{
    constexpr float RANGE = MOTOR_CAP - IDLE_THRUST;

    // Around X and Y, a diagonal has x + y on one side and its opposite on the other; the other
    // diagonal, x - y. Around Z, the two motors of a diagonal have the same. So the four are apart
    // by twice the larger of a and b, or by a + b + 2 |z| if it is more.
    float x = demand.x;
    float y = demand.y;
    float a = std::fabs(x + y);
    float b = std::fabs(x - y);
    const float spread = 2.0F * std::max(a, b);
    const bool isTiltReduced = spread > RANGE;
    if (isTiltReduced)
    {
        const float share = RANGE / spread;
        x *= share;
        y *= share;
        a *= share;
        b *= share;
    }
    // What the throttle leaves around Z once it has moved for X and Y: up to the nearer limit.
    const float most = std::max(a, b);
    const float level = std::max(std::min(throttle, MOTOR_CAP - most), IDLE_THRUST + most);
    const float left = std::min(level - IDLE_THRUST - most, MOTOR_CAP - most - level);
    // The rounding may leave a hair under zero.
    const float fitting = std::max((RANGE - a - b) / 2.0F, 0.0F);
    const float mostZ = std::min(fitting, std::max(YAW_ROOM, left));
    const float held = std::clamp(demand.z, -mostZ, mostZ);
    // What the front right and the rear left get of it: the drone is turned the other way than its
    // propellers.
    const float z = spin == motor::MotorSpin::FRONT_RIGHT_CLOCKWISE ? held : -held;

    const motor::MotorThrusts turn{.frontRight = -x - y + z,
                                   .rearLeft = x + y + z,
                                   .frontLeft = x - y - z,
                                   .rearRight = -x + y - z};
    const auto [lowest, highest] =
        std::minmax({turn.frontRight, turn.rearLeft, turn.frontLeft, turn.rearRight});
    // Not std::clamp(): the rounding may cross the two limits, which are the same when the demand
    // takes the whole range.
    const float base = std::max(std::min(throttle, MOTOR_CAP - highest), IDLE_THRUST - lowest);

    const auto thrustOf = [base](float part) {
        return std::clamp(base + part, IDLE_THRUST, MOTOR_CAP);
    };
    return {.thrusts = {.frontRight = thrustOf(turn.frontRight),
                        .rearLeft = thrustOf(turn.rearLeft),
                        .frontLeft = thrustOf(turn.frontLeft),
                        .rearRight = thrustOf(turn.rearRight)},
            .isReduced = isTiltReduced || std::fabs(demand.z) > mostZ};
}

} // namespace quadrille::attitude
