#pragma once

#include "datalink/models/round_trips.hpp"

#include <cstdint>

namespace quadrille::datalink
{

/** @brief What a link layer dropped or refused, and the round trips it measured, since it was made
 */
struct LinkLayerCounters
{
    std::uint32_t failedAfterRetries{}; ///< DATA dropped with no ACK: retries out, neighbour gone
    std::uint32_t refusedWindowFull{};  ///< DATA refused by send(): the window was full
    std::uint32_t refusedNack{};        ///< DATA in flight failed by a NACK of their neighbour
    std::uint32_t duplicates{};         ///< DATA received again, acknowledged and not given up
    std::uint32_t incompatible{};       ///< Neighbours found speaking another version
    std::uint32_t malformed{};          ///< Blocks of an unknown kind, or of a wrong size
    std::uint32_t neighboursFull{};     ///< Beacons and greetings dropped: no place for a new one
    /** @brief Beacons and greetings ignored: their start number held by another place of the link,
     *         the same node heard by a second address */
    std::uint32_t secondAddress{};
    /** @brief Blocks of any kind the transport refused to send, as lost: a DATA is sent again */
    std::uint32_t transportRefused{};
    /** @brief The DATA acknowledged at their first send: a DATA sent again is not measured, as its
     *         ACK may answer any of its sends */
    RoundTrips roundTrips{};
};

} // namespace quadrille::datalink
