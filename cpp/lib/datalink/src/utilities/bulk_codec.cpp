#include "datalink/utilities/bulk_codec.hpp"

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/models/bulk_ack.hpp"
#include "datalink/models/bulk_header.hpp"
#include "datalink/types/link_kind.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink::codec
{
namespace
{
    constexpr unsigned BYTE_BITS = 8;
    constexpr std::uint8_t ACK_WANTED = 0x01;

    // Where each field of the header is, and its size.
    constexpr std::size_t FLAGS_AT = 1;
    constexpr std::size_t SIZE_AT = 2;
    constexpr std::size_t SIZE_BYTES = 2;
    constexpr std::size_t ORIGIN_AT = 4;
    constexpr std::size_t ORIGIN_BYTES = 8;
    constexpr std::size_t START_AT = 12;
    constexpr std::size_t START_BYTES = 4;
    constexpr std::size_t SEQUENCE_AT = 16;
    constexpr std::size_t SEQUENCE_BYTES = BULK_SEQUENCE_BITS / BYTE_BITS;
    constexpr std::size_t BEHIND_AT = 19;
    constexpr std::size_t CRC_AT = 20;
    constexpr std::size_t CRC_BYTES = 4;
    static_assert(CRC_AT + CRC_BYTES == BULK_HEADER_SIZE);

    // The same of the acknowledgement.
    constexpr std::size_t ROOM_AT = 1;
    constexpr std::size_t ACK_ORIGIN_AT = 2;
    constexpr std::size_t ACK_START_AT = 10;
    constexpr std::size_t NEXT_AT = 14;
    constexpr std::size_t NEXT_BYTES = 4;
    constexpr std::size_t ABOVE_AT = 18;
    constexpr std::size_t ABOVE_BYTES = 8;
    static_assert(ABOVE_AT + ABOVE_BYTES == BULK_ACK_SIZE);

    void put(std::span<std::uint8_t> out, std::size_t at, std::size_t size, std::uint64_t value)
    {
        for (std::uint8_t &byte : out.subspan(at, size))
        {
            byte = static_cast<std::uint8_t>(value);
            value >>= BYTE_BITS;
        }
    }

    std::uint64_t get(std::span<const std::uint8_t> bytes, std::size_t at, std::size_t size)
    {
        std::uint64_t value = 0;
        for (std::size_t i = size; i > 0; --i)
        {
            value = (value << BYTE_BITS) | bytes[at + i - 1];
        }
        return value;
    }

    bool isOfKind(std::span<const std::uint8_t> bytes, LinkKind kind)
    {
        return bytes.front() == static_cast<std::uint8_t>(kind);
    }
} // namespace

bool isOfBulkLane(std::span<const std::uint8_t> bytes)
{
    return !bytes.empty() &&
           (isOfKind(bytes, LinkKind::BULK) || isOfKind(bytes, LinkKind::BULK_ACK));
}

void encodeBulkHeader(const BulkHeader &header, std::span<std::uint8_t, BULK_HEADER_SIZE> out)
{
    out[0] = static_cast<std::uint8_t>(LinkKind::BULK);
    out[FLAGS_AT] = header.ackWanted ? ACK_WANTED : 0;
    put(out, SIZE_AT, SIZE_BYTES, header.size);
    put(out, ORIGIN_AT, ORIGIN_BYTES, header.origin);
    put(out, START_AT, START_BYTES, header.start);
    put(out, SEQUENCE_AT, SEQUENCE_BYTES, header.sequence);
    out[BEHIND_AT] = header.behind;
    put(out, CRC_AT, CRC_BYTES, header.crc);
}

std::optional<BulkHeader> decodeBulkHeader(std::span<const std::uint8_t> bytes)
{
    if (bytes.size() < BULK_HEADER_SIZE || !isOfKind(bytes, LinkKind::BULK))
    {
        return std::nullopt;
    }
    const auto size = static_cast<std::size_t>(get(bytes, SIZE_AT, SIZE_BYTES));
    if (size == 0 || size > BULK_PAYLOAD_SIZE)
    {
        return std::nullopt;
    }
    return BulkHeader{
        .ackWanted = (bytes[FLAGS_AT] & ACK_WANTED) != 0U,
        .size = size,
        .origin = get(bytes, ORIGIN_AT, ORIGIN_BYTES),
        .start = static_cast<std::uint32_t>(get(bytes, START_AT, START_BYTES)),
        .sequence = static_cast<std::uint32_t>(get(bytes, SEQUENCE_AT, SEQUENCE_BYTES)),
        .behind = bytes[BEHIND_AT],
        .crc = static_cast<std::uint32_t>(get(bytes, CRC_AT, CRC_BYTES)),
    };
}

void encodeBulkAck(const BulkAck &ack, std::span<std::uint8_t, BULK_ACK_SIZE> out)
{
    out[0] = static_cast<std::uint8_t>(LinkKind::BULK_ACK);
    out[ROOM_AT] = ack.room;
    put(out, ACK_ORIGIN_AT, ORIGIN_BYTES, ack.origin);
    put(out, ACK_START_AT, START_BYTES, ack.start);
    put(out, NEXT_AT, NEXT_BYTES, ack.next);
    put(out, ABOVE_AT, ABOVE_BYTES, ack.above);
}

std::optional<BulkAck> decodeBulkAck(std::span<const std::uint8_t> bytes)
{
    if (bytes.size() != BULK_ACK_SIZE || !isOfKind(bytes, LinkKind::BULK_ACK))
    {
        return std::nullopt;
    }
    return BulkAck{
        .origin = get(bytes, ACK_ORIGIN_AT, ORIGIN_BYTES),
        .start = static_cast<std::uint32_t>(get(bytes, ACK_START_AT, START_BYTES)),
        .next = static_cast<std::uint32_t>(get(bytes, NEXT_AT, NEXT_BYTES)),
        .above = get(bytes, ABOVE_AT, ABOVE_BYTES),
        .room = bytes[ROOM_AT],
    };
}

std::int32_t bulkDistance(std::uint32_t later, std::uint32_t earlier)
{
    // The difference at the top of a word: its sign is the sign of the difference on
    // BULK_SEQUENCE_BITS.
    constexpr unsigned UNUSED_BITS = 32 - BULK_SEQUENCE_BITS;
    return static_cast<std::int32_t>((later - earlier) << UNUSED_BITS) >> UNUSED_BITS;
}

} // namespace quadrille::datalink::codec
