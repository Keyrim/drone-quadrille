#pragma once

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/models/bulk_ack.hpp"
#include "datalink/models/bulk_header.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink::codec
{

/**
 * @brief Tells whether bytes that came from a link are for the bulk lane, not for the link layer
 * @param bytes What an encoded frame of a stream holds, or a datagram
 * @return true when they are the header of a bulk block, or an acknowledgement of bulk blocks
 */
[[nodiscard]] bool isOfBulkLane(std::span<const std::uint8_t> bytes);

/**
 * @brief Writes the header of a bulk block, its numbers little-endian: the kind LinkKind::BULK, the
 *        flags (bit 0, ackWanted), the size on 2 bytes, the origin on 8, the start on 4, the number
 *        on 3, `behind`, the CRC on 4
 * @param header The header
 * @param out Where it is written
 */
void encodeBulkHeader(const BulkHeader &header, std::span<std::uint8_t, BULK_HEADER_SIZE> out);

/**
 * @brief Reads the header of a bulk block
 * @param bytes The bytes received, the header first
 * @return The header; none when the bytes are too few, of another kind, or when the size they give
 *         is 0 or above BULK_PAYLOAD_SIZE
 */
[[nodiscard]] std::optional<BulkHeader> decodeBulkHeader(std::span<const std::uint8_t> bytes);

/**
 * @brief Writes an acknowledgement, its numbers little-endian: the kind LinkKind::BULK_ACK, `room`,
 *        the origin on 8 bytes, the start on 4, `next` on 4, `above` on 8
 * @param ack The acknowledgement
 * @param out Where it is written
 */
void encodeBulkAck(const BulkAck &ack, std::span<std::uint8_t, BULK_ACK_SIZE> out);

/**
 * @brief Reads an acknowledgement
 * @param bytes The bytes received
 * @return The acknowledgement; none when the bytes are not BULK_ACK_SIZE, or of another kind
 */
[[nodiscard]] std::optional<BulkAck> decodeBulkAck(std::span<const std::uint8_t> bytes);

/**
 * @brief Tells how far a number of a bulk block is after another, as they go round
 * @param later A number
 * @param earlier Another
 * @return later - earlier, negative when `later` comes before; right up to half of the numbers
 */
[[nodiscard]] std::int32_t bulkDistance(std::uint32_t later, std::uint32_t earlier);

} // namespace quadrille::datalink::codec
