#pragma once

#include "datalink/types/node_id.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace quadrille::telemetry
{

/** @brief One signal of a group, as the drone described it */
struct ChannelInfo
{
    std::string name;   ///< The name of the channel
    std::string unit;   ///< Its unit; may be empty
    float scale{};      ///< The value of one count
    float offset{0.0F}; ///< The value of the count 0
};

/** @brief One group of a start, as the drone described it */
struct GroupInfo
{
    std::string path;                  ///< Its path: `root`, or names joined by dots
    std::uint16_t naturalHz{};         ///< The rate the group can give, in Hz
    std::uint16_t appliedHz{};         ///< The rate applied when it was described, in Hz
    std::vector<ChannelInfo> channels; ///< Its channels, in the order of the counts
};

/** @brief One start of one drone: what its descriptions say, whole */
struct StartInfo
{
    datalink::NodeId drone{};      ///< The identity of the drone
    std::uint32_t start{};         ///< The number of its start
    std::vector<GroupInfo> groups; ///< Its groups, by index: the bit of the group in a row
};

} // namespace quadrille::telemetry
