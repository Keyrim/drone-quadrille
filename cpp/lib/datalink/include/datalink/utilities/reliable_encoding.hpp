#pragma once

#include "datalink/constants/datalink_constants.hpp"

#include <pb.h>
#include <pb_encode.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink::codec
{

/**
 * @brief Encodes a message into the payload of a record of the reliable delivery
 * @note Writes nothing else than out: from any thread, with no lock, before the bytes are kept.
 * @tparam TMessage The structure nanopb makes of the message
 * @param message The message
 * @param out Where the encoded bytes go, of the size of the payload of a record
 * @return The number of bytes written, or nothing when the message is larger than
 *         RELIABLE_PAYLOAD_SIZE once encoded
 */
template <class TMessage>
[[nodiscard]] std::optional<std::size_t> encodeReliable(
    const TMessage &message, std::span<std::uint8_t, RELIABLE_PAYLOAD_SIZE> out)
{
    pb_ostream_t stream = pb_ostream_from_buffer(out.data(), out.size());
    if (!pb_encode(&stream, nanopb::MessageDescriptor<TMessage>::fields(), &message))
    {
        return std::nullopt;
    }
    return stream.bytes_written;
}

} // namespace quadrille::datalink::codec
