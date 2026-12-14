#pragma once

#include <cstdint>
#include <string_view>

namespace quadrille::baro
{

/** @brief A step that the backend of a barometer runs on the bus */
enum class BaroStep : std::uint8_t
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
[[nodiscard]] std::string_view baroStepName(BaroStep step);

} // namespace quadrille::baro
