#pragma once

#include <cstdint>
#include <string_view>

namespace quadrille::baro
{

/** @brief The state of the barometer, as the rest of the system sees it */
enum class BaroState : std::uint8_t
{
    STARTING,  ///< The barometer is probed and configured for the first time, until its first read
    MEASURING, ///< The barometer gives its samples: from the first read that ends OK
    LOST       ///< The barometer does not answer, or its reads fail: probed again regularly
};

/**
 * @brief The name of a state, as it is written in the logs
 * @param state The state
 * @return "starting", "measuring" or "lost"
 */
[[nodiscard]] std::string_view baroStateName(BaroState state);

} // namespace quadrille::baro
