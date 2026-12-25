#pragma once

#include "sim/types/link_state.hpp"

#include <string_view>

namespace quadrille::sim
{

/**
 * @brief Say where the link with Gazebo is, and what to do about it
 * @param state The state of the link
 * @return A sentence, without its capital nor its full stop, to end a line of the logs
 */
[[nodiscard]] std::string_view describe(LinkState state);

} // namespace quadrille::sim
