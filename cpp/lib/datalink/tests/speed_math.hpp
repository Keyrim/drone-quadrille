#pragma once

#include "datalink.pb.h"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/envelope.hpp"
#include "datalink/services/link_layer.hpp"
#include "datalink/types/link_kind.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/utilities/envelope_codec.hpp"
#include "datalink/utilities/reliable_encoding.hpp"
#include "datalink/utilities/stream_frame.hpp"
#include "test_messages.pb.h"

#include <pb.h>
#include <pb_encode.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

// What the speed test of a link computes: its records, their encoded frames on the line, the
// throughput and its share of the theoretical, in integers only, so that a board prints them with
// no float.

namespace quadrille::datalink::speed
{

/** @brief The records a node that sends sends in a run. The number of their TestSpeed message,
 *         and the bit of the bitmap of the receiver, run 0 to RECORDS - 1; the number of their
 *         reliable record, given by the sender, runs 1 to RECORDS */
constexpr std::uint32_t RECORDS = 2000;

/** @brief The bits of a byte on the line, in 8N1: a start bit, 8 bits of data, a stop bit */
constexpr std::uint32_t BITS_PER_BYTE = 10;

/** @brief The milliseconds of a second */
constexpr std::uint64_t MILLISECONDS = 1000;

/** @brief A whole, in tenths of a percent */
constexpr std::uint64_t WHOLE_IN_TENTHS = 1000;

static_assert(datalink_test_TestSpeed_size == RELIABLE_PAYLOAD_SIZE,
              "test_messages.options: TestSpeed.filler max_size must make a TestSpeed as large as "
              "the payload of a record");

/**
 * @brief Make the message of a record of the speed test, full: its number, and a filler of the
 *        largest size
 * @note Encoded, it takes RELIABLE_PAYLOAD_SIZE bytes, less those its number does not use.
 * @param number The number of the record, 0 to RECORDS - 1
 * @return The message
 */
[[nodiscard]] inline datalink_test_TestSpeed fullMessage(std::uint32_t number)
{
    datalink_test_TestSpeed message = datalink_test_TestSpeed_init_zero;
    message.number = number;
    message.filler.size = sizeof(message.filler.bytes);
    return message;
}

/**
 * @brief Get a throughput
 * @param bytes The bytes carried
 * @param milliseconds The time they took
 * @return The bytes per second, rounded down; 0 for 0 ms; at most the largest std::uint32_t
 */
[[nodiscard]] inline std::uint32_t bytesPerSecond(std::uint64_t bytes, std::uint32_t milliseconds)
{
    if (milliseconds == 0)
    {
        return 0;
    }
    return static_cast<std::uint32_t>(
        std::min<std::uint64_t>(bytes * MILLISECONDS / milliseconds,
                                std::numeric_limits<std::uint32_t>::max()));
}

/**
 * @brief Get the theoretical throughput of a line: the bytes of the records it carries back to
 *        back, RELIABLE_PAYLOAD_SIZE in each encoded frame
 * @param baud The baud rate of the line, in 8N1
 * @param frameBytes The bytes of the encoded frame of a record on the line (recordFrameBytes())
 * @return `baud / 10 x RELIABLE_PAYLOAD_SIZE / frameBytes`, in bytes per second, rounded down; 0
 *         for an encoded frame of 0 bytes
 */
[[nodiscard]] inline std::uint32_t theoretical(std::uint32_t baud, std::size_t frameBytes)
{
    if (frameBytes == 0)
    {
        return 0;
    }
    return static_cast<std::uint32_t>(std::min<std::uint64_t>(
        std::uint64_t{baud / BITS_PER_BYTE} * RELIABLE_PAYLOAD_SIZE / frameBytes,
        std::numeric_limits<std::uint32_t>::max()));
}

/**
 * @brief Get the share of a throughput measured in the theoretical one
 * @param measured The throughput measured, in bytes per second
 * @param theoretical The theoretical throughput, in bytes per second
 * @return The share in tenths of a percent, rounded down, 1000 when they are equal; 0 when the
 *         theoretical is 0; at most the largest std::uint32_t
 */
[[nodiscard]] inline std::uint32_t shareTenths(std::uint32_t measured, std::uint32_t theoretical)
{
    if (theoretical == 0)
    {
        return 0;
    }
    return static_cast<std::uint32_t>(
        std::min<std::uint64_t>(std::uint64_t{measured} * WHOLE_IN_TENTHS / theoretical,
                                std::numeric_limits<std::uint32_t>::max()));
}

/**
 * @brief Get the bytes on the line of the DATA that carries the last record of a run: the full
 *        message numbered RECORDS - 1, in the record numbered RECORDS, in the envelope to a node,
 *        behind the header of a DATA, encoded as on a byte stream
 * @note Encoded through the codecs of datalink, as a sender does: the size follows any change of
 *       the encodings. The identities and the start number are those of the run: the start number
 *       is a varint, whose size depends on its value.
 * @param source The node that sends the record
 * @param start The start number of that node
 * @param destination The node the record goes to
 * @return The bytes of the encoded frame, its delimiter included; 0 when an encoding fails
 */
[[nodiscard]] inline std::size_t recordFrameBytes(NodeId source,
                                                  std::uint32_t start,
                                                  NodeId destination)
{
    // The message, as the sender encodes it into the payload of its record.
    std::array<std::uint8_t, RELIABLE_PAYLOAD_SIZE> message{};
    const std::optional<std::size_t> messageSize =
        codec::encodeReliable(fullMessage(RECORDS - 1), std::span(message));
    if (!messageSize.has_value())
    {
        return 0;
    }

    // The record that holds it, the last of the run, as the sender sends it.
    datalink_ReliableRecord record = datalink_ReliableRecord_init_zero;
    record.sender_start = start;
    record.number = RECORDS;
    record.oldest_held = RECORDS;
    record.message_id = nanopb::MessageDescriptor<datalink_test_TestSpeed>::msgid();
    record.payload.size = static_cast<pb_size_t>(*messageSize);
    std::ranges::copy(std::span(message).first(*messageSize), std::begin(record.payload.bytes));

    // The envelope to the node.
    Envelope envelope{};
    envelope.source = source;
    envelope.destination = Destination::ToNode(destination);
    envelope.messageId = RELIABLE_RECORD_ID;
    pb_ostream_t stream = pb_ostream_from_buffer(envelope.payload.data(), envelope.payload.size());
    if (!pb_encode(&stream, datalink_ReliableRecord_fields, &record))
    {
        return 0;
    }
    envelope.payloadSize = stream.bytes_written;

    // The DATA: its kind, its id in the window of its neighbour, then the envelope.
    constexpr std::size_t dataHeaderSize = FRAME_SIZE - LinkLayer::MAX_ENVELOPE_SIZE;
    std::array<std::uint8_t, FRAME_SIZE> frame{};
    frame.at(0) = static_cast<std::uint8_t>(LinkKind::DATA);
    frame.at(1) = 0; // the id of the DATA in the window of its neighbour: one byte
    const std::size_t envelopeSize =
        codec::encodeEnvelope(envelope, std::span(frame).subspan(dataHeaderSize));
    if (envelopeSize == 0)
    {
        return 0;
    }

    std::array<std::uint8_t, framing::STREAM_FRAME_SIZE> encoded{};
    return framing::encodeStreamFrame(std::span(frame).first(dataHeaderSize + envelopeSize),
                                      encoded);
}

} // namespace quadrille::datalink::speed
