#pragma once

#include <string>
#include <string_view>

namespace quadrille::sim
{

/**
 * @brief Get the name of the Unix socket of the link of a drone:
 *        "quadrille-sim/<GZ_PARTITION>/<drone>", so that two Gazebo of two partitions do not mix
 * @param drone The name of the drone
 * @return The name; its partition is empty when GZ_PARTITION is not set
 */
[[nodiscard]] std::string stepSocketNameOf(std::string_view drone);

} // namespace quadrille::sim
