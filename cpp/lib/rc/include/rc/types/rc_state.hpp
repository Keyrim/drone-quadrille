#pragma once

#include <cstdint>
#include <string_view>

namespace quadrille::rc
{

/** @brief The state of the radio link, as the rest of the system sees it */
enum class RcState : std::uint8_t
{
    STARTING,  ///< No valid frame yet since the power-up
    RECEIVING, ///< Valid frames come
    LOST       ///< No valid frame for the loss timeout, after having received some
};

/**
 * @brief The name of a state, as it is written in the logs
 * @param state The state
 * @return "starting", "receiving" or "lost"
 */
[[nodiscard]] std::string_view rcStateName(RcState state);

} // namespace quadrille::rc
