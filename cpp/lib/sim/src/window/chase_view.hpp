#pragma once

#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>

#include <chrono>
#include <optional>

namespace quadrille::sim
{

/**
 * @brief Where the camera of the window goes to follow the drone as a game does: behind it and
 *        above, level, close at any speed
 *
 * It turns with the heading of the drone, not with its tilt. It moves with the poses of the drone,
 * not with the images: moved between two poses, it would make the drone shake in the image.
 */
class ChaseView
{
  public:
    /**
     * @brief Tell where the camera goes, at each image of the window
     * @param drone The pose of the drone in the world
     * @param now The real time
     * @return The new pose of the camera; none while it is to stay where it is
     */
    [[nodiscard]] std::optional<gz::math::Pose3d> update(const gz::math::Pose3d &drone,
                                                         std::chrono::steady_clock::time_point now);

  private:
    /** @brief What moves; none before the first pose */
    struct State
    {
        gz::math::Pose3d drone;                         ///< The last pose given
        std::chrono::steady_clock::time_point changeAt; ///< When it last changed
        std::chrono::steady_clock::time_point moveAt;   ///< When the camera last moved
        double heading{0.0};                            ///< The last known of the drone, in radians
        double turn{0.0};         ///< The heading of the camera, which goes to it, in radians
        gz::math::Vector3d point; ///< What the camera looks at from its place: goes to the drone
    };

    /** @brief Get the pose of the camera from what moves */
    [[nodiscard]] static gz::math::Pose3d PoseOf(const State &state);

    std::optional<State> m_state;
};

} // namespace quadrille::sim
