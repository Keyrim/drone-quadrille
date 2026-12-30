#pragma once

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/services/abs_bulk_listener.hpp"
#include "datalink/types/link_kind.hpp"
#include "datalink/types/neighbour.hpp"

#include <algorithm>
#include <cstdint>
#include <span>

namespace quadrille::datalink::framing
{

/**
 * @brief Gives a datagram of the bulk lane to its listener: a bulk block, alone in its datagram, or
 *        an acknowledgement, alone in its own
 * @param listener The listener; nullptr drops the datagram
 * @param from The neighbour that sent it
 * @param datagram The bytes received, for which codec::isOfBulkLane() is true
 */
inline void giveBulkDatagram(AbsBulkListener *listener,
                             Neighbour from,
                             std::span<const std::uint8_t> datagram)
{
    if (listener == nullptr)
    {
        return;
    }
    if (datagram.front() == static_cast<std::uint8_t>(LinkKind::BULK_ACK))
    {
        listener->onBulkAck(from, datagram);
        return;
    }
    if (datagram.size() <= BULK_HEADER_SIZE)
    {
        return;
    }
    const std::span<const std::uint8_t> payload = datagram.subspan(BULK_HEADER_SIZE);
    const std::span<std::uint8_t> place =
        listener->onBulkHeader(from, datagram.first(BULK_HEADER_SIZE));
    // A datagram cut by its sender gives no payload: the next header takes the place again.
    if (place.size() == payload.size())
    {
        std::ranges::copy(payload, place.begin());
        listener->onBulkPayload();
    }
}

} // namespace quadrille::datalink::framing
