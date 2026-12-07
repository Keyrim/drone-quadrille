#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/** @brief What a link layer dropped or refused, since it was made */
struct LinkLayerCounters
{
    std::uint32_t failedAfterRetries{}; ///< DATA dropped with no ACK after their retries
    std::uint32_t refusedWindowFull{};  ///< DATA refused by send(): the window was full
    std::uint32_t refusedNack{};        ///< NACK received: a frame refused by the neighbour
    std::uint32_t duplicates{};         ///< DATA received again, acknowledged and not given up
    std::uint32_t incompatible{};       ///< Neighbours found speaking another version
    std::uint32_t malformed{};          ///< Blocks of an unknown kind, or of a wrong size
    std::uint32_t neighboursFull{};     ///< Greetings dropped: no place for a new neighbour
};

} // namespace quadrille::datalink
