#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/** @brief What a node layer relayed for the other nodes, and what it dropped, since it was made */
struct NodeLayerCounters
{
    std::uint32_t noRoute{};       ///< Messages to a node unknown, lost, or reached on their link
    std::uint32_t unknownSource{}; ///< Messages from a node not heard, or lost
    /** @brief Envelopes, or announcements, that do not decode; DatalinkManager::counters() adds
     *         the payloads of the messages and reliable records that do not decode */
    std::uint32_t malformed{};
    std::uint32_t noNodeOfType{}; ///< Messages to a type with no node heard to send them to
    /** @brief Blocks not given to a link: its link layer refused them (not up, window full, too
     *         large), or the link of their route is missing */
    std::uint32_t linkRefused{};
    std::uint32_t tableFull{}; ///< Announcements of a new node ignored: no place in the table
    /** @brief Messages of another node given to the route of a node other than this one, once per
     *         route; those its link refused are counted in linkRefused too. The announcements
     *         forwarded are not counted */
    std::uint32_t relayed{};
};

} // namespace quadrille::datalink
