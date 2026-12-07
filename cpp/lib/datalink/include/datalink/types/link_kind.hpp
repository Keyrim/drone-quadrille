#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/**
 * @brief The kind of a block of the link layer: its first byte
 * @note The values are those of the protocol of the links, never changed: a block names its kind
 *       on the wire.
 */
enum class LinkKind : std::uint8_t
{
    DATA = 1,       ///< [kind][id][envelope]: an envelope, acknowledged by an ACK of the same id
    ACK = 2,        ///< [kind][id]: the acknowledgement of a DATA
    HELLO = 3,      ///< [kind][version][start]: the greeting of a neighbour that starts
    HELLO_ACK = 4,  ///< [kind][version][start]: the answer to a HELLO
    NACK = 5,       ///< [kind][id]: a frame refused; id 0 when the receiver is not connected
    KEEPALIVE = 6,  ///< [kind]: sent to a neighbour that nothing was sent to for a while
    DATA_NO_ACK = 7 ///< [kind][envelope]: an envelope that is not acknowledged
};

} // namespace quadrille::datalink
