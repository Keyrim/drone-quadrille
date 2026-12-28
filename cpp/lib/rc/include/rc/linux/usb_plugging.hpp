#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>

namespace quadrille::rc
{

/**
 * @brief Tell when an input device was plugged in, among the others: Linux numbers each one as it
 *        is plugged in, and never gives a number again before the laptop restarts
 * @note The number of the event device, /dev/input/event*, does not tell it: Linux gives that of a
 *       device unplugged to the next one plugged in. Allocates: on the laptop only.
 * @param device The link of /sys from an event device to its input device, as
 *        /sys/class/input/event17/device
 * @return The number of the input device, the higher the later it was plugged in; none when the
 *         link leads nowhere, as once the device is unplugged, or to something else
 */
[[nodiscard]] std::optional<std::uint64_t> pluggingOf(const std::filesystem::path &device);

} // namespace quadrille::rc
