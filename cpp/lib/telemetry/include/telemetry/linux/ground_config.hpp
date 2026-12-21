#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace quadrille::telemetry
{

/** @brief The rate asked of one node of the tree of groups */
struct GroundConfigEntry
{
    std::string path;   ///< `root`, or names joined by dots
    std::uint16_t hz{}; ///< The rate, in Hz; 0 turns the node off
};

/** @brief The configuration of telemetry the ground holds: the rates of the nodes it names */
struct GroundConfig
{
    std::vector<GroundConfigEntry> entries; ///< In the order of the file
};

} // namespace quadrille::telemetry
