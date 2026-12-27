#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>

namespace quadrille::rc
{

/**
 * @brief Find the file in which Linux counts the transfers of a USB device
 * @note Allocates: on the laptop only.
 * @param device A device of /sys that the USB device gives, its links followed: an input device for
 *        instance
 * @return The file "urbnum" of the nearest of its parents that has one: farther up, that of a hub
 *         counts the transfers of the hub. Empty when none has one, as for a device that is not
 *         plugged in by USB
 */
[[nodiscard]] std::filesystem::path transfersFileOf(const std::filesystem::path &device);

/**
 * @brief Read the transfers that Linux counted of a USB device since it was plugged in
 * @param file The file, from transfersFileOf()
 * @return The count; none when the file cannot be read, as once the device is unplugged, or does
 *         not hold a number
 */
[[nodiscard]] std::optional<std::uint32_t> transfersIn(const std::filesystem::path &file);

} // namespace quadrille::rc
