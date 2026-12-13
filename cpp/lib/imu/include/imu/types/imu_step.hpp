#pragma once

#include <cstdint>
#include <string_view>

namespace quadrille::imu
{

/** @brief A step that the backend of an IMU runs on the bus */
enum class ImuStep : std::uint8_t
{
    PROBE,     ///< Check that the chip is there and is the right one
    CONFIGURE, ///< Write the registers of the chip
    READ       ///< Read a sample
};

/**
 * @brief The name of a step, as it is written in the logs
 * @param step The step
 * @return "probe", "configure" or "read"
 */
[[nodiscard]] std::string_view imuStepName(ImuStep step);

} // namespace quadrille::imu
