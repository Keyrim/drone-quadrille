#include "datalink/constants/bulk_constants.hpp"
#include "datalink/models/bulk_ack.hpp"
#include "datalink/models/bulk_header.hpp"
#include "datalink/utilities/bulk_codec.hpp"
#include "datalink/utilities/crc32.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{
namespace
{

    TEST(BulkCodec, ReadsBackAHeader)
    {
        const BulkHeader header{.ackWanted = true,
                                .size = BULK_PAYLOAD_SIZE,
                                .origin = 0x0123456789ABCDEFULL,
                                .start = 0xFEDCBA98U,
                                .sequence = 0xABCDEFU,
                                .behind = 63,
                                .crc = 0x12345678U};
        std::array<std::uint8_t, BULK_HEADER_SIZE> bytes{};

        codec::encodeBulkHeader(header, bytes);
        const BulkHeader read = codec::decodeBulkHeader(bytes).value_or(BulkHeader{});

        EXPECT_TRUE(read.ackWanted);
        EXPECT_EQ(read.size, header.size);
        EXPECT_EQ(read.origin, header.origin);
        EXPECT_EQ(read.start, header.start);
        EXPECT_EQ(read.sequence, header.sequence);
        EXPECT_EQ(read.behind, header.behind);
        EXPECT_EQ(read.crc, header.crc);
        EXPECT_TRUE(codec::isOfBulkLane(bytes));
    }

    TEST(BulkCodec, RefusesAHeaderWithNoPayloadOrTooLong)
    {
        std::array<std::uint8_t, BULK_HEADER_SIZE> bytes{};
        codec::encodeBulkHeader({.size = 1}, bytes);
        EXPECT_TRUE(codec::decodeBulkHeader(bytes).has_value());

        codec::encodeBulkHeader({.size = 0}, bytes);
        EXPECT_FALSE(codec::decodeBulkHeader(bytes).has_value());
        codec::encodeBulkHeader({.size = BULK_PAYLOAD_SIZE + 1}, bytes);
        EXPECT_FALSE(codec::decodeBulkHeader(bytes).has_value());
        EXPECT_FALSE(codec::decodeBulkHeader(std::span{bytes}.first(BULK_HEADER_SIZE - 1)));
    }

    TEST(BulkCodec, ReadsBackAnAcknowledgement)
    {
        const BulkAck ack{.origin = 0x1122334455667788ULL,
                          .start = 7,
                          .next = 0xFFFFFFU,
                          .above = 0x8000000000000001ULL,
                          .room = 40};
        std::array<std::uint8_t, BULK_ACK_SIZE> bytes{};

        codec::encodeBulkAck(ack, bytes);
        const BulkAck read = codec::decodeBulkAck(bytes).value_or(BulkAck{});

        EXPECT_EQ(read.origin, ack.origin);
        EXPECT_EQ(read.start, ack.start);
        EXPECT_EQ(read.next, ack.next);
        EXPECT_EQ(read.above, ack.above);
        EXPECT_EQ(read.room, ack.room);
        EXPECT_TRUE(codec::isOfBulkLane(bytes));
        EXPECT_FALSE(codec::decodeBulkAck(std::span{bytes}.first(BULK_ACK_SIZE - 1)));
    }

    TEST(BulkCodec, CountsTheDistanceAcrossTheEndOfTheNumbers)
    {
        EXPECT_EQ(codec::bulkDistance(5, 3), 2);
        EXPECT_EQ(codec::bulkDistance(3, 5), -2);
        EXPECT_EQ(codec::bulkDistance(1, 0xFFFFFFU), 2);
        EXPECT_EQ(codec::bulkDistance(0xFFFFFFU, 1), -2);
    }

    TEST(Crc32, MatchesTheCheckValue)
    {
        const std::array<std::uint8_t, 9> text{'1', '2', '3', '4', '5', '6', '7', '8', '9'};

        EXPECT_EQ(checksum::crc32(text), 0xCBF43926U);
        EXPECT_EQ(checksum::crc32({}), 0U);
    }

    TEST(Crc32, IsTheSameWhereverTheBytesAre)
    {
        constexpr std::size_t RUN = 16;
        constexpr std::size_t SIZE = 5 * RUN;
        std::array<std::uint8_t, SIZE> bytes{};
        for (std::size_t i = 0; i < bytes.size(); ++i)
        {
            bytes.at(i) = static_cast<std::uint8_t>(i % RUN);
        }

        // The runs are the same: an address not aligned gives the same CRC.
        std::array<std::uint8_t, SIZE + 1> shifted{};
        std::ranges::copy(bytes, std::span{shifted}.subspan(1).begin());
        EXPECT_EQ(checksum::crc32(std::span{shifted}.subspan(1)), checksum::crc32(bytes));
    }

} // namespace
} // namespace quadrille::datalink
