#pragma once

#include <cstdint>
#include <string_view>

namespace quadrille::imu
{

/** @brief The state of the compass, as the rest of the system sees it */
enum class CompassState : std::uint8_t
{
    MEASURING, ///< The compass answered its last read
    LOST       ///< The last read of the compass failed, or its last configuration
};

/**
 * @brief The name of a state, as it is written in the logs
 * @param state The state
 * @return "measuring" or "lost"
 */
[[nodiscard]] std::string_view compassStateName(CompassState state);

} // namespace quadrille::imu
