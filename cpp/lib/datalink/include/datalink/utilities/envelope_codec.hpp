#pragma once

#include "datalink/models/envelope.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink::codec
{

/**
 * @brief Encodes an envelope
 * @param envelope The envelope; its payloadSize is at most PAYLOAD_SIZE
 * @param out Where the encoded bytes go
 * @return The number of bytes written (at most BLOCK_SIZE - 2 for an envelope that fits), 0 when
 *         the payload size is too large or `out` too small
 */
[[nodiscard]] std::size_t encodeEnvelope(const Envelope &envelope, std::span<std::uint8_t> out);

/**
 * @brief Decodes an envelope
 * @param bytes The encoded envelope
 * @return The envelope, or nothing when the bytes are not an envelope: not Protocol Buffers, no
 *         destination, an unknown node type, or a payload larger than PAYLOAD_SIZE
 */
[[nodiscard]] std::optional<Envelope> decodeEnvelope(std::span<const std::uint8_t> bytes);

} // namespace quadrille::datalink::codec
