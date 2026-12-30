#include "datalink/constants/bulk_constants.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/bulk_header.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/framing_decoder.hpp"
#include "datalink/utilities/bulk_codec.hpp"
#include "datalink/utilities/crc16.hpp"
#include "datalink/utilities/crc32.hpp"
#include "datalink/utilities/stream_frame.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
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

    Bytes frameOf(std::span<const std::uint8_t> frame)
    {
        Bytes out(framing::STREAM_FRAME_SIZE);
        const std::size_t size = framing::encodeStreamFrame(frame, out);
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

    /** The encoded form of a frame of any size, built with the reference: the encoder refuses a
     * long one. */
    Bytes referenceFrame(std::span<const std::uint8_t> frame)
    {
        Bytes payload(frame.begin(), frame.end());
        const std::uint16_t crc = checksum::crc16CcittFalse(frame);
        payload.push_back(static_cast<std::uint8_t>(crc >> BYTE_SHIFT));
        payload.push_back(static_cast<std::uint8_t>(crc & BYTE_MAX));
        Bytes out = referenceCobsEncode(payload);
        out.push_back(0x00);
        return out;
    }

    Bytes patternFrame(std::size_t size)
    {
        Bytes frame(size);
        for (std::size_t i = 0; i < size; ++i)
        {
            frame[i] = static_cast<std::uint8_t>((i * PATTERN_STEP + 1U) % PATTERN_MODULUS);
        }
        return frame;
    }

    /** A decoder with its buffer, and the frames it gave. */
    struct Fixture
    {
        std::array<std::uint8_t, FramingDecoder::DECODER_BUFFER_SIZE> buffer{};
        FramingDecoder decoder{buffer};
        std::vector<Bytes> frames;

        void feed(std::span<const std::uint8_t> bytes)
        {
            decoder.feed(bytes, [this](std::span<const std::uint8_t> frame) {
                frames.emplace_back(frame.begin(), frame.end());
            });
        }

        /** Feeds a stream in chunks, raw bytes for `place` coming after its first frame; how many
         *  times they were told whole. */
        int feedWithRaw(std::span<const std::uint8_t> stream, std::size_t chunk, Bytes &place)
        {
            int rawEnds = 0;
            const auto onFrame = [this, &place](std::span<const std::uint8_t> frame) {
                frames.emplace_back(frame.begin(), frame.end());
                if (frames.size() == 1)
                {
                    decoder.takeRaw(place.size(), place);
                }
            };
            for (; !stream.empty(); stream = stream.subspan(std::min(chunk, stream.size())))
            {
                decoder.feed(stream.first(std::min(chunk, stream.size())), onFrame, [&rawEnds] {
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

    TEST(Framing, RoundTripsAFrameWithZeros)
    {
        const Bytes frame{0, 1, 0, 0, 2, 0};
        Fixture f;

        f.feed(frameOf(frame));

        ASSERT_EQ(f.frames.size(), 1U);
        EXPECT_EQ(f.frames[0], frame);
        EXPECT_EQ(f.dropped(), 0U);
    }

    TEST(Framing, RoundTripsEverySizeUpToAFrame)
    {
        Fixture f;
        for (std::size_t size = 0; size <= FRAME_SIZE; ++size)
        {
            f.feed(frameOf(patternFrame(size)));
        }

        ASSERT_EQ(f.frames.size(), FRAME_SIZE + 1);
        for (std::size_t size = 0; size <= FRAME_SIZE; ++size)
        {
            EXPECT_EQ(f.frames[size], patternFrame(size)) << size;
        }
        EXPECT_EQ(f.dropped(), 0U);
    }

    TEST(Framing, RoundTripsAFrameOfOnlyZerosAndOnlyOnes)
    {
        Fixture f;
        f.feed(frameOf(Bytes(FRAME_SIZE, 0x00)));
        f.feed(frameOf(Bytes(FRAME_SIZE, BYTE_MAX)));

        ASSERT_EQ(f.frames.size(), 2U);
        EXPECT_EQ(f.frames[0], Bytes(FRAME_SIZE, 0x00));
        EXPECT_EQ(f.frames[1], Bytes(FRAME_SIZE, BYTE_MAX));
    }

    TEST(Framing, EncodesAsTheReferenceDoes)
    {
        for (const std::size_t size : {0U, 1U, 5U, 251U, 252U, 253U})
        {
            const Bytes frame = patternFrame(size);
            EXPECT_EQ(frameOf(frame), referenceFrame(frame)) << size;
        }
        const Bytes zeros(FRAME_SIZE, 0x00);
        EXPECT_EQ(frameOf(zeros), referenceFrame(zeros));
    }

    constexpr std::uint8_t FULL_CODE = 0xFF;
    constexpr std::size_t FULL_RUN = 254;

    /** A frame of n non-zero bytes whose two CRC bytes are non-zero too: the payload (frame and
     *  CRC) then has a run of n + 2 non-zero bytes. */
    Bytes nonZeroFrameWithNonZeroCrc(std::size_t size)
    {
        for (std::size_t offset = 0; offset < FULL_RUN; ++offset)
        {
            Bytes frame(size);
            for (std::size_t i = 0; i < size; ++i)
            {
                frame[i] = static_cast<std::uint8_t>(((i + offset) % FULL_RUN) + 1U);
            }
            const std::uint16_t crc = checksum::crc16CcittFalse(frame);
            if ((crc >> BYTE_SHIFT) != 0 && (crc & BYTE_MAX) != 0)
            {
                return frame;
            }
        }
        return {};
    }

    /** A frame of FRAME_SIZE non-zero bytes whose CRC has a non-zero high byte and a zero low
     *  byte: the payload (frame and CRC) is a run of FULL_RUN non-zero bytes, then a zero. About
     *  one CRC in 256 has a zero low byte; the first two bytes of the frame are varied until one
     *  does. */
    Bytes fullFrameWithZeroCrcLowByte()
    {
        for (std::size_t variant = 0; variant < FULL_RUN * FULL_RUN; ++variant)
        {
            Bytes frame(FRAME_SIZE);
            for (std::size_t i = 0; i < FRAME_SIZE; ++i)
            {
                frame[i] = static_cast<std::uint8_t>((i % FULL_RUN) + 1U);
            }
            frame[0] = static_cast<std::uint8_t>((variant % FULL_RUN) + 1U);
            frame[1] = static_cast<std::uint8_t>((variant / FULL_RUN) + 1U);
            const std::uint16_t crc = checksum::crc16CcittFalse(frame);
            if ((crc >> BYTE_SHIFT) != 0 && (crc & BYTE_MAX) == 0)
            {
                return frame;
            }
        }
        return {};
    }

    void appendCrc(Bytes &bytes, std::span<const std::uint8_t> frame)
    {
        const std::uint16_t crc = checksum::crc16CcittFalse(frame);
        bytes.push_back(static_cast<std::uint8_t>(crc >> BYTE_SHIFT));
        bytes.push_back(static_cast<std::uint8_t>(crc & BYTE_MAX));
    }

    TEST(Framing, RoundTripsNonZeroFramesAroundTheGroupBoundary)
    {
        // The payload is the frame and 2 CRC bytes: 252 gives a run of exactly 254, and 253 is
        // FRAME_SIZE, the largest frame.
        static_assert(FRAME_SIZE == FULL_RUN - 1, "the sizes below are the boundary of the group");
        for (const std::size_t size : {FULL_RUN - 4, FULL_RUN - 3, FULL_RUN - 2, FULL_RUN - 1})
        {
            const Bytes frame = nonZeroFrameWithNonZeroCrc(size);
            ASSERT_EQ(frame.size(), size);
            Fixture f;

            f.feed(frameOf(frame));

            ASSERT_EQ(f.frames.size(), 1U) << size;
            EXPECT_EQ(f.frames[0], frame) << size;
            EXPECT_EQ(f.dropped(), 0U) << size;
        }
    }

    TEST(Framing, RoundTripsARunFollowedByAZeroAroundTheGroupBoundary)
    {
        for (const std::size_t run : {FULL_RUN - 5, FULL_RUN - 4, FULL_RUN - 3, FULL_RUN - 2})
        {
            Bytes frame = nonZeroFrameWithNonZeroCrc(run);
            frame.push_back(0x00);
            Fixture f;

            f.feed(frameOf(frame));

            ASSERT_EQ(f.frames.size(), 1U) << run;
            EXPECT_EQ(f.frames[0], frame) << run;
            EXPECT_EQ(f.dropped(), 0U) << run;
        }
    }

    TEST(Framing, EncodesAFullGroupAsItsLiteralBytes)
    {
        // Frame of 252 non-zero bytes: with the CRC, 254 non-zero bytes, one full group, then end.
        const Bytes frame = nonZeroFrameWithNonZeroCrc(252);
        Bytes expected{FULL_CODE};
        expected.insert(expected.end(), frame.begin(), frame.end());
        appendCrc(expected, frame);
        expected.push_back(0x00);
        Fixture f;

        EXPECT_EQ(frameOf(frame), expected);
        f.feed(expected);
        ASSERT_EQ(f.frames.size(), 1U);
        EXPECT_EQ(f.frames[0], frame);
    }

    TEST(Framing, EncodesAFullGroupAndOneMoreByteAsItsLiteralBytes)
    {
        // 253 non-zero bytes and the CRC: a full group, then a group of one byte (code 2).
        const Bytes frame = nonZeroFrameWithNonZeroCrc(253);
        Bytes payload = frame;
        appendCrc(payload, frame);
        Bytes expected{FULL_CODE};
        expected.insert(expected.end(), payload.begin(), payload.begin() + FULL_RUN);
        expected.push_back(2);
        expected.push_back(payload.back());
        expected.push_back(0x00);

        EXPECT_EQ(frameOf(frame), expected);
    }

    TEST(Framing, EncodesAFullGroupThenTheZeroCrcLowByteAsItsLiteralBytes)
    {
        // A frame of FRAME_SIZE non-zero bytes and a CRC that ends with a zero: FF, the 254
        // non-zero bytes (the frame and the high byte of the CRC), 01 for the empty group before
        // the zero byte of the CRC, then the delimiter.
        const Bytes frame = fullFrameWithZeroCrcLowByte();
        ASSERT_EQ(frame.size(), FRAME_SIZE);
        Bytes expected{FULL_CODE};
        expected.insert(expected.end(), frame.begin(), frame.end());
        expected.push_back(
            static_cast<std::uint8_t>(checksum::crc16CcittFalse(frame) >> BYTE_SHIFT));
        expected.push_back(1);
        expected.push_back(1);
        expected.push_back(0x00);
        Fixture f;

        EXPECT_EQ(frameOf(frame), expected);
        EXPECT_EQ(referenceFrame(frame), expected);
        f.feed(expected);
        ASSERT_EQ(f.frames.size(), 1U);
        EXPECT_EQ(f.frames[0], frame);
        EXPECT_EQ(f.dropped(), 0U);
    }

    TEST(Framing, TakesBytesInAnyChunks)
    {
        const Bytes frame = patternFrame(100);
        const Bytes encoded = frameOf(frame);
        Fixture f;

        for (const std::uint8_t byte : encoded)
        {
            f.feed(std::span<const std::uint8_t>(&byte, 1));
        }

        ASSERT_EQ(f.frames.size(), 1U);
        EXPECT_EQ(f.frames[0], frame);
    }

    TEST(Framing, ResyncsAfterGarbage)
    {
        const Bytes frame{9, 8, 7};
        Bytes stream{GARBAGE_CODE, GARBAGE_A, GARBAGE_B, 0x00};
        const Bytes encoded = frameOf(frame);
        stream.insert(stream.end(), encoded.begin(), encoded.end());
        Fixture f;

        f.feed(stream);

        ASSERT_EQ(f.frames.size(), 1U);
        EXPECT_EQ(f.frames[0], frame);
        const TransportCounters c = f.decoder.counters();
        EXPECT_EQ(c.droppedCobs + c.droppedCrc, 1U);
        EXPECT_EQ(c.droppedOversize, 0U);
    }

    TEST(Framing, IgnoresTwoDelimitersInARow)
    {
        const Bytes frame{4, 5};
        Bytes stream{0x00, 0x00};
        const Bytes encoded = frameOf(frame);
        stream.insert(stream.end(), encoded.begin(), encoded.end());
        Fixture f;

        f.feed(stream);

        ASSERT_EQ(f.frames.size(), 1U);
        EXPECT_EQ(f.dropped(), 0U);
    }

    TEST(Framing, CountsAFrameShorterThanItsCrcAsCrc)
    {
        // COBS of one byte {0x42}, then the delimiter: decodes to 1 byte, fewer than the 2 of a
        // CRC.
        const Bytes stream{0x02, 0x42, 0x00};
        Fixture f;

        f.feed(stream);

        EXPECT_TRUE(f.frames.empty());
        EXPECT_EQ(f.decoder.counters().droppedCrc, 1U);
    }

    TEST(Framing, EveryBitFlippedIsCaught)
    {
        const Bytes encoded = frameOf(patternFrame(40));

        for (std::size_t byte = 0; byte + 1 < encoded.size(); ++byte)
        {
            for (std::size_t bit = 0; bit < BIT_COUNT; ++bit)
            {
                Bytes damaged = encoded;
                damaged[byte] ^= static_cast<std::uint8_t>(1U << bit);
                Fixture f;

                f.feed(damaged);

                EXPECT_TRUE(f.frames.empty()) << byte << "/" << bit;
                EXPECT_GE(f.dropped(), 1U) << byte << "/" << bit;
            }
        }
    }

    TEST(Framing, DropsAnOversizeFrameAndCountsIt)
    {
        const Bytes next{1, 2, 3};
        Bytes stream = referenceFrame(patternFrame(FRAME_SIZE + 1));
        const Bytes encoded = frameOf(next);
        stream.insert(stream.end(), encoded.begin(), encoded.end());
        Fixture f;

        f.feed(stream);

        ASSERT_EQ(f.frames.size(), 1U);
        EXPECT_EQ(f.frames[0], next);
        const TransportCounters c = f.decoder.counters();
        EXPECT_EQ(c.droppedOversize, 1U);
        EXPECT_EQ(c.droppedCobs, 0U);
        EXPECT_EQ(c.droppedCrc, 0U);
    }

    /** Random bytes, from a fixed seed, with a 0x00 now and then so that encoded frames end. */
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

    TEST(Framing, RandomBytesNeverGiveAFrameWithABadCrc)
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
            const std::size_t before = f.frames.size();
            f.feed(all.subspan(start, i + 1 - start));
            if (f.frames.size() > before)
            {
                // What the decoder saw, decoded again by the reference: its CRC must be valid.
                const Bytes seen = referenceCobsDecode(all.subspan(start, i - start));
                EXPECT_TRUE(crcIsValid(seen));
                EXPECT_EQ(f.frames.back().size() + framing::CRC_SIZE, seen.size());
            }
            start = i + 1;
        }

        EXPECT_GT(f.dropped(), 0U);
    }

    TEST(Framing, EncodeRefusesASmallOutput)
    {
        const Bytes frame = patternFrame(FRAME_SIZE);
        Bytes out(framing::STREAM_FRAME_SIZE - 1);

        EXPECT_EQ(framing::encodeStreamFrame(frame, out), 0U);
    }

    TEST(Framing, EncodeRefusesAFrameLongerThanFrameSize)
    {
        const Bytes frame = patternFrame(FRAME_SIZE + 1);
        Bytes out(framing::STREAM_FRAME_SIZE + SPARE_BYTES);

        EXPECT_EQ(framing::encodeStreamFrame(frame, out), 0U);
    }

    TEST(Framing, FullFrameFitsExactlyStreamFrameSize)
    {
        // The worst case: no zero in the frame, so no group is shortened.
        const Bytes frame(FRAME_SIZE, 0x55);
        Bytes out(framing::STREAM_FRAME_SIZE);

        const std::size_t size = framing::encodeStreamFrame(frame, out);

        EXPECT_GT(size, 0U);
        EXPECT_LE(size, framing::STREAM_FRAME_SIZE);
        EXPECT_EQ(out[size - 1], 0x00);
    }

    TEST(Framing, CopiesTheRawBytesAfterAFrameWhateverTheChunks)
    {
        // The raw bytes have zeros, which would cut encoded frames.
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

            EXPECT_EQ(f.frames, (std::vector<Bytes>{header, after})) << chunk;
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

        ASSERT_EQ(f.frames.size(), 1U);
        EXPECT_EQ(f.frames[0], next);
    }

    TEST(Framing, ReadsFramesAgainOnceTheRawBytesAreAbandoned)
    {
        // The sender restarted in the middle of a run: what comes is encoded frames again.
        constexpr std::size_t RUN = 100;
        const Bytes next{6};
        Fixture f;
        Bytes place(RUN);
        f.decoder.takeRaw(place.size(), place);
        f.feed(Bytes{1, 2, 3});
        ASSERT_TRUE(f.decoder.isTakingRaw());

        f.decoder.abandonRaw();
        f.feed(frameOf(next));

        ASSERT_EQ(f.frames.size(), 1U);
        EXPECT_EQ(f.frames[0], next);
    }

    /** The payload of a bulk block that no 0x00 cuts, and whose end, 0xFF, read as a code of COBS,
     *  opens a group over what follows; `first` tells two payloads apart. */
    Bytes payloadWithNoZero(std::size_t size, std::uint8_t first)
    {
        Bytes payload(size);
        for (std::size_t i = 0; i < size; ++i)
        {
            payload[i] = static_cast<std::uint8_t>(((i + first) % BYTE_MAX) + 1U);
        }
        payload.back() = BYTE_MAX;
        return payload;
    }

    /** What goes on a UART before the payload of a bulk block. */
    Bytes encodedHeaderOf(std::span<const std::uint8_t> payload)
    {
        std::array<std::uint8_t, BULK_HEADER_SIZE> header{};
        codec::encodeBulkHeader({.size = payload.size(), .crc = checksum::crc32(payload)}, header);
        Bytes out(framing::STREAM_FRAME_SIZE);
        out.resize(framing::encodeStreamFrameBeforeRaw(header, out));
        return out;
    }

    /** A bulk block as it goes on a UART. */
    Bytes blockOnTheLine(std::span<const std::uint8_t> payload)
    {
        Bytes out = encodedHeaderOf(payload);
        out.insert(out.end(), payload.begin(), payload.end());
        return out;
    }

    /** The end of a UART that receives bulk blocks: a decoder, the frames that are no header, and
     *  the payloads that came whole. */
    struct BlockReceiver
    {
        std::array<std::uint8_t, FramingDecoder::DECODER_BUFFER_SIZE> buffer{};
        FramingDecoder decoder{buffer};
        std::uint32_t crc{0};
        Bytes place;
        std::vector<Bytes> frames;
        std::vector<Bytes> payloads;

        void feed(std::span<const std::uint8_t> bytes)
        {
            const auto onFrame = [this](std::span<const std::uint8_t> frame) {
                const std::optional<BulkHeader> header = codec::decodeBulkHeader(frame);
                if (!header.has_value())
                {
                    frames.emplace_back(frame.begin(), frame.end());
                    return;
                }
                crc = header->crc;
                place.assign(header->size, 0);
                decoder.takeRaw(place.size(), place);
            };
            decoder.feed(bytes, onFrame, [this] {
                if (checksum::crc32(place) == crc)
                {
                    payloads.push_back(place);
                }
            });
        }
    };

    /** The payloads tried: read as COBS, the short one ends in a group left open, the long one in
     *  an encoded frame longer than any. */
    constexpr std::array<std::size_t, 2> PAYLOAD_SIZES{40, BULK_PAYLOAD_SIZE};

    TEST(Framing, GivesTheBlocksAndTheFramesAmongThem)
    {
        const Bytes frame{1, 2, 3};
        for (const std::size_t size : PAYLOAD_SIZES)
        {
            const Bytes one = payloadWithNoZero(size, 1);
            const Bytes two = payloadWithNoZero(size, 2);
            BlockReceiver receiver;

            receiver.feed(blockOnTheLine(one));
            receiver.feed(frameOf(frame));
            receiver.feed(blockOnTheLine(two));
            receiver.feed(blockOnTheLine(one));

            EXPECT_EQ(receiver.payloads, (std::vector<Bytes>{one, two, one})) << size;
            EXPECT_EQ(receiver.frames, std::vector<Bytes>{frame}) << size;
            const TransportCounters c = receiver.decoder.counters();
            EXPECT_EQ(c.droppedCobs + c.droppedCrc + c.droppedOversize, 0U) << size;
        }
    }

    TEST(Framing, ADamagedHeaderCostsItsBlockOnly)
    {
        for (const std::size_t size : PAYLOAD_SIZES)
        {
            const Bytes hit = payloadWithNoZero(size, 1);
            const Bytes next = payloadWithNoZero(size, 2);
            const Bytes last = payloadWithNoZero(size, 3);
            for (std::size_t at = 0; at < encodedHeaderOf(hit).size(); ++at)
            {
                Bytes damaged = blockOnTheLine(hit);
                damaged[at] ^= 1U;
                BlockReceiver receiver;

                receiver.feed(damaged);
                receiver.feed(blockOnTheLine(next));
                receiver.feed(blockOnTheLine(last));

                EXPECT_EQ(receiver.payloads, (std::vector<Bytes>{next, last})) << size << "/" << at;
            }
        }
    }

    TEST(Framing, AByteLostInAPayloadCostsItsBlockOnly)
    {
        for (const std::size_t size : PAYLOAD_SIZES)
        {
            const Bytes hit = payloadWithNoZero(size, 1);
            const Bytes next = payloadWithNoZero(size, 2);
            const Bytes last = payloadWithNoZero(size, 3);
            const std::size_t headerSize = encodedHeaderOf(hit).size();
            for (const std::size_t at : {std::size_t{0}, size / 2, size - 1})
            {
                Bytes cut = blockOnTheLine(hit);
                cut.erase(cut.begin() + static_cast<std::ptrdiff_t>(headerSize + at));
                BlockReceiver receiver;

                receiver.feed(cut);
                receiver.feed(blockOnTheLine(next));
                receiver.feed(blockOnTheLine(last));

                EXPECT_EQ(receiver.payloads, (std::vector<Bytes>{next, last})) << size << "/" << at;
            }
        }
    }

    TEST(Framing, EncodeBeforeRawNeedsOneByteMore)
    {
        const Bytes frame{1, 2, 3};
        const Bytes encoded = frameOf(frame);
        const std::size_t needed = encoded.size() + 1;
        Bytes out(needed);

        EXPECT_EQ(framing::encodeStreamFrameBeforeRaw(frame, std::span(out).first(needed - 1)), 0U);
        EXPECT_EQ(framing::encodeStreamFrameBeforeRaw(frame, {}), 0U);
        ASSERT_EQ(framing::encodeStreamFrameBeforeRaw(frame, out), needed);
        EXPECT_EQ(out.front(), 0x00);
        EXPECT_EQ(Bytes(out.begin() + 1, out.end()), encoded);
    }

} // namespace
} // namespace quadrille::datalink
