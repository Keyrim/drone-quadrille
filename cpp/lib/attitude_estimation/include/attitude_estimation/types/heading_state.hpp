#pragma once

#include <cstdint>
#include <string_view>

namespace quadrille::attitude_estimation
{

/** @brief What the heading follows */
enum class HeadingState : std::uint8_t
{
    DRIFTING, ///< The gyroscope alone: no field of the compass is accepted
    CORRECTED ///< The gyroscope, corrected by the compass
};

/**
 * @brief The name of a state, as it is written in the logs
 * @param state The state
 * @return "drifting" or "corrected"
 */
[[nodiscard]] std::string_view headingStateName(HeadingState state);

} // namespace quadrille::attitude_estimation
