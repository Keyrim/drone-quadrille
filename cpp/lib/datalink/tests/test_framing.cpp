#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/framing_decoder.hpp"
#include "datalink/utilities/crc16.hpp"
#include "datalink/utilities/stream_frame.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <random>
#include <span>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    constexpr std::uint32_t SEED = 20261207;
    constexpr std::size_t RANDOM_BYTES = 100000;
    constexpr std::size_t MAX_RUN_BETWEEN_DELIMITERS = 400;
    constexpr std::uint8_t BYTE_MAX = 0xFF;
    constexpr unsigned BYTE_SHIFT = 8;
    constexpr std::size_t PATTERN_STEP = 7;
    constexpr std::size_t PATTERN_MODULUS = 251;
    constexpr std::size_t BIT_COUNT = 8;
    constexpr std::size_t SPARE_BYTES = 10;
    constexpr std::uint8_t GARBAGE_CODE = 0x05;
    constexpr std::uint8_t GARBAGE_A = 0x41;
    constexpr std::uint8_t GARBAGE_B = 0x42;

    using Bytes = std::vector<std::uint8_t>;

    Bytes frameOf(std::span<const std::uint8_t> block)
    {
        Bytes out(framing::STREAM_FRAME_SIZE);
        const std::size_t size = framing::encodeStreamFrame(block, out);
        out.resize(size);
        return out;
    }

    /** COBS of bytes, written again here as a reference: no delimiter. */
    Bytes referenceCobsEncode(std::span<const std::uint8_t> bytes)
    {
        Bytes out;
        std::size_t codeAt = 0;
        out.push_back(0);
        std::uint8_t code = 1;
        for (const std::uint8_t byte : bytes)
        {
            if (code == BYTE_MAX) // a full group: the next one opens only when a byte follows
            {
                out[codeAt] = code;
                codeAt = out.size();
                out.push_back(0);
                code = 1;
            }
            if (byte == 0)
            {
                out[codeAt] = code;
                codeAt = out.size();
                out.push_back(0);
                code = 1;
            }
            else
            {
                out.push_back(byte);
                ++code;
            }
        }
        out[codeAt] = code;
        return out;
    }

    /** COBS decoding written again here as a reference; an empty result for a bad input. */
    Bytes referenceCobsDecode(std::span<const std::uint8_t> encoded)
    {
        Bytes out;
        std::size_t i = 0;
        while (i < encoded.size())
        {
            const std::size_t code = encoded[i++];
            if (code == 0 || i + code - 1 > encoded.size())
            {
                return {};
            }
            out.insert(out.end(),
                       encoded.begin() + static_cast<std::ptrdiff_t>(i),
                       encoded.begin() + static_cast<std::ptrdiff_t>(i + code - 1));
            i += code - 1;
            if (code != BYTE_MAX && i < encoded.size())
            {
                out.push_back(0);
            }
        }
        return out;
    }

    /** A frame of a block of any size, built with the reference: the encoder refuses a long one. */
    Bytes referenceFrame(std::span<const std::uint8_t> block)
    {
        Bytes payload(block.begin(), block.end());
        const std::uint16_t crc = checksum::crc16CcittFalse(block);
        payload.push_back(static_cast<std::uint8_t>(crc >> BYTE_SHIFT));
        payload.push_back(static_cast<std::uint8_t>(crc & BYTE_MAX));
        Bytes out = referenceCobsEncode(payload);
        out.push_back(0x00);
        return out;
    }

    Bytes patternBlock(std::size_t size)
    {
        Bytes block(size);
        for (std::size_t i = 0; i < size; ++i)
        {
            block[i] = static_cast<std::uint8_t>((i * PATTERN_STEP + 1U) % PATTERN_MODULUS);
        }
        return block;
    }

    /** A decoder with its buffer, and the blocks it gave. */
    struct Fixture
    {
        std::array<std::uint8_t, FramingDecoder::DECODER_BUFFER_SIZE> buffer{};
        FramingDecoder decoder{buffer};
        std::vector<Bytes> blocks;

        void feed(std::span<const std::uint8_t> bytes)
        {
            decoder.feed(bytes, [this](std::span<const std::uint8_t> block) {
                blocks.emplace_back(block.begin(), block.end());
            });
        }

        /** Feeds a stream in chunks, raw bytes for `place` coming after its first frame; how many
         *  times they were told whole. */
        int feedWithRaw(std::span<const std::uint8_t> stream, std::size_t chunk, Bytes &place)
        {
            int rawEnds = 0;
            const auto onBlock = [this, &place](std::span<const std::uint8_t> block) {
                blocks.emplace_back(block.begin(), block.end());
                if (blocks.size() == 1)
                {
                    decoder.takeRaw(place.size(), place);
                }
            };
            for (; !stream.empty(); stream = stream.subspan(std::min(chunk, stream.size())))
            {
                decoder.feed(stream.first(std::min(chunk, stream.size())), onBlock, [&rawEnds] {
                    ++rawEnds;
                });
            }
            return rawEnds;
        }

        [[nodiscard]] std::uint32_t dropped() const
        {
            const TransportCounters c = decoder.counters();
            return c.droppedCobs + c.droppedCrc + c.droppedOversize;
        }
    };

    TEST(Framing, RoundTripsABlockWithZeros)
    {
        const Bytes block{0, 1, 0, 0, 2, 0};
        Fixture f;

        f.feed(frameOf(block));

        ASSERT_EQ(f.blocks.size(), 1U);
        EXPECT_EQ(f.blocks[0], block);
        EXPECT_EQ(f.dropped(), 0U);
    }

    TEST(Framing, RoundTripsEverySizeUpToABlock)
    {
        Fixture f;
        for (std::size_t size = 0; size <= BLOCK_SIZE; ++size)
        {
            f.feed(frameOf(patternBlock(size)));
        }

        ASSERT_EQ(f.blocks.size(), BLOCK_SIZE + 1);
        for (std::size_t size = 0; size <= BLOCK_SIZE; ++size)
        {
            EXPECT_EQ(f.blocks[size], patternBlock(size)) << size;
        }
        EXPECT_EQ(f.dropped(), 0U);
    }

    TEST(Framing, RoundTripsABlockOfOnlyZerosAndOnlyOnes)
    {
        Fixture f;
        f.feed(frameOf(Bytes(BLOCK_SIZE, 0x00)));
        f.feed(frameOf(Bytes(BLOCK_SIZE, BYTE_MAX)));

        ASSERT_EQ(f.blocks.size(), 2U);
        EXPECT_EQ(f.blocks[0], Bytes(BLOCK_SIZE, 0x00));
        EXPECT_EQ(f.blocks[1], Bytes(BLOCK_SIZE, BYTE_MAX));
    }

    TEST(Framing, EncodesAsTheReferenceDoes)
    {
        for (const std::size_t size : {0U, 1U, 5U, 251U, 252U, 253U})
        {
            const Bytes block = patternBlock(size);
            EXPECT_EQ(frameOf(block), referenceFrame(block)) << size;
        }
        const Bytes zeros(BLOCK_SIZE, 0x00);
        EXPECT_EQ(frameOf(zeros), referenceFrame(zeros));
    }

    constexpr std::uint8_t FULL_CODE = 0xFF;
    constexpr std::size_t FULL_RUN = 254;

    /** A block of n non-zero bytes whose two CRC bytes are non-zero too: the payload (block and
     *  CRC) then has a run of n + 2 non-zero bytes. */
    Bytes nonZeroBlockWithNonZeroCrc(std::size_t size)
    {
        for (std::size_t offset = 0; offset < FULL_RUN; ++offset)
        {
            Bytes block(size);
            for (std::size_t i = 0; i < size; ++i)
            {
                block[i] = static_cast<std::uint8_t>(((i + offset) % FULL_RUN) + 1U);
            }
            const std::uint16_t crc = checksum::crc16CcittFalse(block);
            if ((crc >> BYTE_SHIFT) != 0 && (crc & BYTE_MAX) != 0)
            {
                return block;
            }
        }
        return {};
    }

    /** A block of BLOCK_SIZE non-zero bytes whose CRC has a non-zero high byte and a zero low
     *  byte: the payload (block and CRC) is a run of FULL_RUN non-zero bytes, then a zero. About
     *  one CRC in 256 has a zero low byte; the first two bytes of the block are varied until one
     *  does. */
    Bytes fullBlockWithZeroCrcLowByte()
    {
        for (std::size_t variant = 0; variant < FULL_RUN * FULL_RUN; ++variant)
        {
            Bytes block(BLOCK_SIZE);
            for (std::size_t i = 0; i < BLOCK_SIZE; ++i)
            {
                block[i] = static_cast<std::uint8_t>((i % FULL_RUN) + 1U);
            }
            block[0] = static_cast<std::uint8_t>((variant % FULL_RUN) + 1U);
            block[1] = static_cast<std::uint8_t>((variant / FULL_RUN) + 1U);
            const std::uint16_t crc = checksum::crc16CcittFalse(block);
            if ((crc >> BYTE_SHIFT) != 0 && (crc & BYTE_MAX) == 0)
            {
                return block;
            }
        }
        return {};
    }

    void appendCrc(Bytes &bytes, std::span<const std::uint8_t> block)
    {
        const std::uint16_t crc = checksum::crc16CcittFalse(block);
        bytes.push_back(static_cast<std::uint8_t>(crc >> BYTE_SHIFT));
        bytes.push_back(static_cast<std::uint8_t>(crc & BYTE_MAX));
    }

    TEST(Framing, RoundTripsNonZeroBlocksAroundTheGroupBoundary)
    {
        // The payload is the block and 2 CRC bytes: 252 gives a run of exactly 254, and 253 is
        // BLOCK_SIZE, the largest block.
        static_assert(BLOCK_SIZE == FULL_RUN - 1, "the sizes below are the boundary of the group");
        for (const std::size_t size : {FULL_RUN - 4, FULL_RUN - 3, FULL_RUN - 2, FULL_RUN - 1})
        {
            const Bytes block = nonZeroBlockWithNonZeroCrc(size);
            ASSERT_EQ(block.size(), size);
            Fixture f;

            f.feed(frameOf(block));

            ASSERT_EQ(f.blocks.size(), 1U) << size;
            EXPECT_EQ(f.blocks[0], block) << size;
            EXPECT_EQ(f.dropped(), 0U) << size;
        }
    }

    TEST(Framing, RoundTripsARunFollowedByAZeroAroundTheGroupBoundary)
    {
        for (const std::size_t run : {FULL_RUN - 5, FULL_RUN - 4, FULL_RUN - 3, FULL_RUN - 2})
        {
            Bytes block = nonZeroBlockWithNonZeroCrc(run);
            block.push_back(0x00);
            Fixture f;

            f.feed(frameOf(block));

            ASSERT_EQ(f.blocks.size(), 1U) << run;
            EXPECT_EQ(f.blocks[0], block) << run;
            EXPECT_EQ(f.dropped(), 0U) << run;
        }
    }

    TEST(Framing, EncodesAFullGroupAsItsLiteralBytes)
    {
        // Block of 252 non-zero bytes: with the CRC, 254 non-zero bytes, one full group, then end.
        const Bytes block = nonZeroBlockWithNonZeroCrc(252);
        Bytes expected{FULL_CODE};
        expected.insert(expected.end(), block.begin(), block.end());
        appendCrc(expected, block);
        expected.push_back(0x00);
        Fixture f;

        EXPECT_EQ(frameOf(block), expected);
        f.feed(expected);
        ASSERT_EQ(f.blocks.size(), 1U);
        EXPECT_EQ(f.blocks[0], block);
    }

    TEST(Framing, EncodesAFullGroupAndOneMoreByteAsItsLiteralBytes)
    {
        // 253 non-zero bytes and the CRC: a full group, then a group of one byte (code 2).
        const Bytes block = nonZeroBlockWithNonZeroCrc(253);
        Bytes payload = block;
        appendCrc(payload, block);
        Bytes expected{FULL_CODE};
        expected.insert(expected.end(), payload.begin(), payload.begin() + FULL_RUN);
        expected.push_back(2);
        expected.push_back(payload.back());
        expected.push_back(0x00);

        EXPECT_EQ(frameOf(block), expected);
    }

    TEST(Framing, EncodesAFullGroupThenTheZeroCrcLowByteAsItsLiteralBytes)
    {
        // A block of BLOCK_SIZE non-zero bytes and a CRC that ends with a zero: FF, the 254
        // non-zero bytes (the block and the high byte of the CRC), 01 for the empty group before
        // the zero byte of the CRC, then the delimiter.
        const Bytes block = fullBlockWithZeroCrcLowByte();
        ASSERT_EQ(block.size(), BLOCK_SIZE);
        Bytes expected{FULL_CODE};
        expected.insert(expected.end(), block.begin(), block.end());
        expected.push_back(
            static_cast<std::uint8_t>(checksum::crc16CcittFalse(block) >> BYTE_SHIFT));
        expected.push_back(1);
        expected.push_back(1);
        expected.push_back(0x00);
        Fixture f;

        EXPECT_EQ(frameOf(block), expected);
        EXPECT_EQ(referenceFrame(block), expected);
        f.feed(expected);
        ASSERT_EQ(f.blocks.size(), 1U);
        EXPECT_EQ(f.blocks[0], block);
        EXPECT_EQ(f.dropped(), 0U);
    }

    TEST(Framing, TakesBytesInAnyChunks)
    {
        const Bytes block = patternBlock(100);
        const Bytes frame = frameOf(block);
        Fixture f;

        for (const std::uint8_t byte : frame)
        {
            f.feed(std::span<const std::uint8_t>(&byte, 1));
        }

        ASSERT_EQ(f.blocks.size(), 1U);
        EXPECT_EQ(f.blocks[0], block);
    }

    TEST(Framing, ResyncsAfterGarbage)
    {
        const Bytes block{9, 8, 7};
        Bytes stream{GARBAGE_CODE, GARBAGE_A, GARBAGE_B, 0x00};
        const Bytes frame = frameOf(block);
        stream.insert(stream.end(), frame.begin(), frame.end());
        Fixture f;

        f.feed(stream);

        ASSERT_EQ(f.blocks.size(), 1U);
        EXPECT_EQ(f.blocks[0], block);
        const TransportCounters c = f.decoder.counters();
        EXPECT_EQ(c.droppedCobs + c.droppedCrc, 1U);
        EXPECT_EQ(c.droppedOversize, 0U);
    }

    TEST(Framing, IgnoresTwoDelimitersInARow)
    {
        const Bytes block{4, 5};
        Bytes stream{0x00, 0x00};
        const Bytes frame = frameOf(block);
        stream.insert(stream.end(), frame.begin(), frame.end());
        Fixture f;

        f.feed(stream);

        ASSERT_EQ(f.blocks.size(), 1U);
        EXPECT_EQ(f.dropped(), 0U);
    }

    TEST(Framing, CountsAFrameShorterThanItsCrcAsCrc)
    {
        // COBS of one byte {0x42}, then the delimiter: decodes to 1 byte, fewer than the 2 of a
        // CRC.
        const Bytes stream{0x02, 0x42, 0x00};
        Fixture f;

        f.feed(stream);

        EXPECT_TRUE(f.blocks.empty());
        EXPECT_EQ(f.decoder.counters().droppedCrc, 1U);
    }

    TEST(Framing, EveryBitFlippedIsCaught)
    {
        const Bytes frame = frameOf(patternBlock(40));

        for (std::size_t byte = 0; byte + 1 < frame.size(); ++byte)
        {
            for (std::size_t bit = 0; bit < BIT_COUNT; ++bit)
            {
                Bytes damaged = frame;
                damaged[byte] ^= static_cast<std::uint8_t>(1U << bit);
                Fixture f;

                f.feed(damaged);

                EXPECT_TRUE(f.blocks.empty()) << byte << "/" << bit;
                EXPECT_GE(f.dropped(), 1U) << byte << "/" << bit;
            }
        }
    }

    TEST(Framing, DropsAnOversizeFrameAndCountsIt)
    {
        const Bytes next{1, 2, 3};
        Bytes stream = referenceFrame(patternBlock(BLOCK_SIZE + 1));
        const Bytes frame = frameOf(next);
        stream.insert(stream.end(), frame.begin(), frame.end());
        Fixture f;

        f.feed(stream);

        ASSERT_EQ(f.blocks.size(), 1U);
        EXPECT_EQ(f.blocks[0], next);
        const TransportCounters c = f.decoder.counters();
        EXPECT_EQ(c.droppedOversize, 1U);
        EXPECT_EQ(c.droppedCobs, 0U);
        EXPECT_EQ(c.droppedCrc, 0U);
    }

    /** Random bytes, from a fixed seed, with a 0x00 now and then so that frames end. */
    Bytes randomStream()
    {
        // NOLINTNEXTLINE(cert-msc32-c,cert-msc51-cpp): a fixed seed, so that a run is reproducible
        std::mt19937 generator(SEED);
        Bytes stream(RANDOM_BYTES);
        for (std::uint8_t &byte : stream)
        {
            byte = static_cast<std::uint8_t>((generator() % BYTE_MAX) + 1U);
        }
        for (std::size_t i = 0; i < stream.size();
             i += 1 + (generator() % MAX_RUN_BETWEEN_DELIMITERS))
        {
            stream[i] = 0x00;
        }
        return stream;
    }

    /** True when the CRC at the end of a decoded frame matches the bytes before it. */
    bool crcIsValid(std::span<const std::uint8_t> decoded)
    {
        if (decoded.size() < framing::CRC_SIZE)
        {
            return false;
        }
        const std::size_t size = decoded.size() - framing::CRC_SIZE;
        const auto expected = static_cast<std::uint16_t>(
            (static_cast<unsigned>(decoded[size]) << BYTE_SHIFT) | decoded[size + 1]);
        return checksum::crc16CcittFalse(decoded.first(size)) == expected;
    }

    TEST(Framing, RandomBytesNeverGiveABlockWithABadCrc)
    {
        const Bytes stream = randomStream();
        const std::span<const std::uint8_t> all(stream);
        Fixture f;
        std::size_t start = 0;

        for (std::size_t i = 0; i < stream.size(); ++i)
        {
            if (stream[i] != 0x00)
            {
                continue;
            }
            const std::size_t before = f.blocks.size();
            f.feed(all.subspan(start, i + 1 - start));
            if (f.blocks.size() > before)
            {
                // What the decoder saw, decoded again by the reference: its CRC must be valid.
                const Bytes seen = referenceCobsDecode(all.subspan(start, i - start));
                EXPECT_TRUE(crcIsValid(seen));
                EXPECT_EQ(f.blocks.back().size() + framing::CRC_SIZE, seen.size());
            }
            start = i + 1;
        }

        EXPECT_GT(f.dropped(), 0U);
    }

    TEST(Framing, EncodeRefusesASmallOutput)
    {
        const Bytes block = patternBlock(BLOCK_SIZE);
        Bytes out(framing::STREAM_FRAME_SIZE - 1);

        EXPECT_EQ(framing::encodeStreamFrame(block, out), 0U);
    }

    TEST(Framing, EncodeRefusesABlockLongerThanBlockSize)
    {
        const Bytes block = patternBlock(BLOCK_SIZE + 1);
        Bytes out(framing::STREAM_FRAME_SIZE + SPARE_BYTES);

        EXPECT_EQ(framing::encodeStreamFrame(block, out), 0U);
    }

    TEST(Framing, FullBlockFitsExactlyStreamFrameSize)
    {
        // The worst case: no zero in the block, so no group is shortened.
        const Bytes block(BLOCK_SIZE, 0x55);
        Bytes out(framing::STREAM_FRAME_SIZE);

        const std::size_t size = framing::encodeStreamFrame(block, out);

        EXPECT_GT(size, 0U);
        EXPECT_LE(size, framing::STREAM_FRAME_SIZE);
        EXPECT_EQ(out[size - 1], 0x00);
    }

    TEST(Framing, CopiesTheRawBytesAfterAFrameWhateverTheChunks)
    {
        // The raw bytes have zeros, which would cut frames.
        const Bytes header{1, 2, 3};
        const Bytes raw{0, 9, 0, 0, 8, 7};
        const Bytes after{4, 5};
        Bytes stream = frameOf(header);
        stream.insert(stream.end(), raw.begin(), raw.end());
        const Bytes last = frameOf(after);
        stream.insert(stream.end(), last.begin(), last.end());

        for (std::size_t chunk = 1; chunk <= stream.size(); ++chunk)
        {
            Fixture f;
            Bytes place(raw.size());
            const int rawEnds = f.feedWithRaw(stream, chunk, place);

            EXPECT_EQ(f.blocks, (std::vector<Bytes>{header, after})) << chunk;
            EXPECT_EQ(place, raw) << chunk;
            EXPECT_EQ(rawEnds, 1) << chunk;
            EXPECT_EQ(f.dropped(), 0U) << chunk;
        }
    }

    TEST(Framing, SkipsTheRawBytesWithNoPlace)
    {
        const Bytes next{6};
        Fixture f;
        f.decoder.takeRaw(3, {});
        f.feed(Bytes{0, 1, 0});
        EXPECT_FALSE(f.decoder.isTakingRaw());

        f.feed(frameOf(next));

        ASSERT_EQ(f.blocks.size(), 1U);
        EXPECT_EQ(f.blocks[0], next);
    }

    TEST(Framing, ReadsFramesAgainOnceTheRawBytesAreAbandoned)
    {
        // The sender restarted in the middle of a run: what comes is frames again.
        constexpr std::size_t RUN = 100;
        const Bytes next{6};
        Fixture f;
        Bytes place(RUN);
        f.decoder.takeRaw(place.size(), place);
        f.feed(Bytes{1, 2, 3});
        ASSERT_TRUE(f.decoder.isTakingRaw());

        f.decoder.abandonRaw();
        f.feed(frameOf(next));

        ASSERT_EQ(f.blocks.size(), 1U);
        EXPECT_EQ(f.blocks[0], next);
    }

} // namespace
} // namespace quadrille::datalink
