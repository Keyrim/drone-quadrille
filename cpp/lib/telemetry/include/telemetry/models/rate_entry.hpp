#pragma once

#include <cstdint>
#include <string_view>

namespace quadrille::telemetry
{

/** @brief A rate the configuration sets to a node of the tree and the nodes under it */
struct RateEntry
{
    std::string_view path; ///< The path of the node: `root`, or names joined by '.'
    std::uint16_t hz;      ///< The rate, in Hz; 0 turns the groups off
};

} // namespace quadrille::telemetry
