#pragma once

#include <gz/math/Vector3.hh>

#include <array>

namespace quadrille::sim
{

/**
 * @brief A vector of Gazebo as one of a frame
 * @param vector The vector of Gazebo
 * @return Its x, y and z, in single precision
 */
[[nodiscard]] inline std::array<float, 3> vectorOf(const gz::math::Vector3d &vector)
{
    return {static_cast<float>(vector.X()),
            static_cast<float>(vector.Y()),
            static_cast<float>(vector.Z())};
}

} // namespace quadrille::sim
