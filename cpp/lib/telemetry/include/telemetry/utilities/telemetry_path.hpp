#pragma once

#include <string_view>

namespace quadrille::telemetry
{

/**
 * @brief Test a name of a node or of a channel
 * @param name The name
 * @return True if it is 1 to PATH_SIZE characters of [a-z0-9_-]
 */
[[nodiscard]] bool isValidName(std::string_view name);

/**
 * @brief Test a path
 * @param path The path
 * @return True if it is `root`, or valid names joined by '.', at most PATH_SIZE characters
 */
[[nodiscard]] bool isValidPath(std::string_view path);

/**
 * @brief Test if a node is under a node of the configuration, or is it
 * @param nodePath The path of the node
 * @param entryPath The path of the entry: `imu` covers `imu.gyro`, not `imu2.gyro`; `root` covers
 *                  every path
 * @return True if the entry covers the node
 */
[[nodiscard]] bool pathFollows(std::string_view nodePath, std::string_view entryPath);

} // namespace quadrille::telemetry
