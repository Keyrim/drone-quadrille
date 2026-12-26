#include "window/chase_view.hpp"

#include <gz/math/Angle.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>

namespace quadrille::sim
{

namespace
{

    /** @brief How far the camera is behind the point that it follows, in metres */
    constexpr double BEHIND = 1.5;

    /** @brief How far it is above, in metres */
    constexpr double ABOVE = 0.6;

    /** @brief Its least height, in metres: the ground is at 0 */
    constexpr double LOWEST = 0.3;

    /** @brief How far the drone gets from the point at most, in metres, whatever its speed */
    constexpr double FARTHEST = 0.7;

    /** @brief The time constant of the point, in seconds */
    constexpr double POINT_TIME = 0.1;

    /** @brief The time constant of the heading of the camera, in seconds */
    constexpr double TURN_TIME = 0.25;

    /** @brief The time without a new pose after which the world is paused, not between two poses */
    constexpr std::chrono::milliseconds PAUSE{100};

    /** @brief The part of the way done in a time by what goes to its goal with a time constant */
    double partOf(double seconds, double timeConstant)
    {
        return 1.0 - std::exp(-seconds / timeConstant);
    }

    /**
     * @brief Get the heading of the drone, in radians
     * @return Its turn about the vertical, which a tilt about a level axis does not change; none
     *         when it is on its back, where a flip would turn it half round
     */
    std::optional<double> headingOf(const gz::math::Quaterniond &attitude)
    {
        // The cosine of the tilt.
        const double up = attitude.ZAxis().Z();
        if (up < 0.0)
        {
            return std::nullopt;
        }
        constexpr double HALF_ANGLE = 0.5; // A quaternion holds half the angle.
        return std::atan2(attitude.Z(), attitude.W()) / HALF_ANGLE;
    }

    /** @brief Tell whether two poses are the same to the last digit: the == of gz-math takes for
     * the same two positions less than 1 mm apart, as those of a drone that goes slowly */
    bool areSame(const gz::math::Pose3d &one, const gz::math::Pose3d &other)
    {
        return one.Pos().Equal(other.Pos(), 0.0) && one.Rot().Equal(other.Rot(), 0.0);
    }

} // namespace

std::optional<gz::math::Pose3d> ChaseView::update(const gz::math::Pose3d &drone,
                                                  std::chrono::steady_clock::time_point now)
{
    if (!m_state)
    {
        const double heading = headingOf(drone.Rot()).value_or(0.0);
        m_state = State{.drone = drone,
                        .changeAt = now,
                        .moveAt = now,
                        .heading = heading,
                        .turn = heading,
                        .point = drone.Pos()};
        return PoseOf(*m_state);
    }
    State &state = *m_state;
    if (!areSame(drone, state.drone))
    {
        state.drone = drone;
        state.changeAt = now;
    }
    else if (now - state.changeAt < PAUSE)
    {
        return std::nullopt;
    }
    const double seconds = std::chrono::duration<double>{now - state.moveAt}.count();
    state.moveAt = now;

    state.heading = headingOf(drone.Rot()).value_or(state.heading);
    const gz::math::Angle left{state.heading - state.turn};
    state.turn += left.Normalized().Radian() * partOf(seconds, TURN_TIME);

    state.point += (drone.Pos() - state.point) * partOf(seconds, POINT_TIME);
    const gz::math::Vector3d gap = drone.Pos() - state.point;
    if (gap.Length() > FARTHEST)
    {
        state.point = drone.Pos() - (gap.Normalized() * FARTHEST);
    }
    return PoseOf(state);
}

gz::math::Pose3d ChaseView::PoseOf(const State &state)
{
    gz::math::Vector3d place =
        state.point +
        gz::math::Vector3d{-BEHIND * std::cos(state.turn), -BEHIND * std::sin(state.turn), ABOVE};
    place.Z(std::max(place.Z(), LOWEST));
    const gz::math::Vector3d sight = state.drone.Pos() - place;
    const double pitch = std::atan2(-sight.Z(), std::hypot(sight.X(), sight.Y()));
    const double yaw = std::atan2(sight.Y(), sight.X());
    return {place, gz::math::Quaterniond{0.0, pitch, yaw}};
}

} // namespace quadrille::sim
