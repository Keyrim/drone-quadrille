#pragma once

#include "datalink/types/node_id.hpp"

#include <cstddef>
#include <cstdint>

namespace quadrille::datalink
{

/** @brief What goes before the payload of a bulk block, on every hop */
struct BulkHeader
{
    bool ackWanted{false};    ///< The sender of the hop asks for an acknowledgement at once
    std::size_t size{};       ///< The bytes of the payload, 1 to BULK_PAYLOAD_SIZE
    NodeId origin{};          ///< The node that filled the block
    std::uint32_t start{};    ///< The start number of the origin
    std::uint32_t sequence{}; ///< The number of the block in its start, on BULK_SEQUENCE_BITS
    /** @brief No block more than this many numbers before this one may still come: neither the
     * sender of the hop nor the one before it holds it */
    std::uint8_t behind{};
    std::uint32_t crc{}; ///< checksum::crc32() of the payload
};

} // namespace quadrille::datalink
