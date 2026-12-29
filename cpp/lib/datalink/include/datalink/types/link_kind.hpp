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
    DATA = 1,      ///< [kind][id][envelope]: an envelope, acknowledged by an ACK of the same id
    ACK = 2,       ///< [kind][id]: the acknowledgement of a DATA
    HELLO = 3,     ///< [kind][version][start]: the greeting of a neighbour that starts
    HELLO_ACK = 4, ///< [kind][version][start]: the answer to a HELLO
    /** @brief [kind][id]: a frame refused, the receiver not connected; the id is always 0, and
     *         the node that gets one puts its neighbour down, whatever id it reads */
    NACK = 5,
    KEEPALIVE = 6,   ///< [kind]: sent to a neighbour that nothing was sent to for a while
    DATA_NO_ACK = 7, ///< [kind][envelope]: an envelope that is not acknowledged
    /** @brief [kind][version][start]: broadcast at a period to the neighbours the link reaches, so
     *         that they greet the node; it refreshes nothing */
    BEACON = 8,
    /** @brief The header of a bulk block, then its payload: not of the link layer, which refuses
     * it, but of the bulk lane (AbsBulkLink) */
    BULK = 9,
    BULK_ACK = 10 ///< The acknowledgement of bulk blocks, of the bulk lane too
};

} // namespace quadrille::datalink
