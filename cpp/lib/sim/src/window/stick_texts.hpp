#pragma once

#include "sim/types/sticks_state.hpp"

#include <string>
#include <string_view>

namespace quadrille::sim
{

/**
 * @brief Get the number shown for a stick that comes back to its centre: roll, pitch or yaw
 * @param stick The stick, from -1 to 1
 * @return The nearest whole number from -50 to 50, held within
 */
[[nodiscard]] int centredNumberOf(float stick);

/**
 * @brief Get the number shown for the throttle
 * @param throttle The throttle, from 0 to 1
 * @return The nearest whole number from 0 to 100, held within
 */
[[nodiscard]] int throttleNumberOf(float throttle);

/**
 * @brief Write a number with its sign, so that a side is not taken for the other
 * @param number The number
 * @return "+32", "-12" or "0"
 */
[[nodiscard]] std::string signedTextOf(int number);

/**
 * @brief Get what is shown in the place of the sticks
 * @param state The state of the sticks
 * @return What is wrong, or what to do; empty when the sticks are known
 */
[[nodiscard]] std::string_view bannerOf(SticksState state);

} // namespace quadrille::sim
