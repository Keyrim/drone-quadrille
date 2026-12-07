#include "datalink/utilities/envelope_codec.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/envelope.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <random>
#include <span>

namespace quadrille::datalink
{
namespace
{

    constexpr NodeId SOURCE = 0x1122334455667788ULL;
    constexpr NodeId OTHER_NODE = 0xAABBCCDD00112233ULL;
    constexpr std::uint32_t MESSAGE_ID = 101;
    constexpr std::size_t SOME_PAYLOAD = 10;
    constexpr unsigned PATTERN_STEP = 7;
    constexpr unsigned FIXED_SEED = 12345;
    constexpr int RANDOM_BUFFERS = 10000;

    Envelope makeEnvelope(Destination destination, std::size_t payloadSize)
    {
        Envelope envelope;
        envelope.source = SOURCE;
        envelope.destination = destination;
        envelope.messageId = MESSAGE_ID;
        envelope.payloadSize = payloadSize;
        for (std::size_t i = 0; i < payloadSize; ++i)
        {
            envelope.payload[i] = static_cast<std::uint8_t>((i * PATTERN_STEP) + 1);
        }
        return envelope;
    }

    void expectSame(const Envelope &expected, const std::optional<Envelope> &decoded)
    {
        if (!decoded.has_value())
        {
            ADD_FAILURE() << "the envelope was not decoded";
            return;
        }
        const Envelope &actual = decoded.value();
        EXPECT_EQ(actual.source, expected.source);
        EXPECT_EQ(actual.destination, expected.destination);
        EXPECT_EQ(actual.messageId, expected.messageId);
        ASSERT_EQ(actual.payloadSize, expected.payloadSize);
        EXPECT_TRUE(std::equal(expected.payload.begin(),
                               std::next(expected.payload.begin(),
                                         static_cast<std::ptrdiff_t>(expected.payloadSize)),
                               actual.payload.begin()));
    }

    TEST(EnvelopeCodec, RoundTripsToANode)
    {
        const Envelope envelope = makeEnvelope(Destination::ToNode(OTHER_NODE), SOME_PAYLOAD);
        std::array<std::uint8_t, BLOCK_SIZE> bytes{};

        const std::size_t size = codec::encodeEnvelope(envelope, bytes);
        ASSERT_GT(size, 0U);
        const auto decoded = codec::decodeEnvelope(std::span(bytes).first(size));

        expectSame(envelope, decoded);
    }

    TEST(EnvelopeCodec, RoundTripsToAType)
    {
        const Envelope envelope = makeEnvelope(Destination::EveryNodeOf(NodeType::BACKEND), 0);
        std::array<std::uint8_t, BLOCK_SIZE> bytes{};

        const std::size_t size = codec::encodeEnvelope(envelope, bytes);
        ASSERT_GT(size, 0U);
        const auto decoded = codec::decodeEnvelope(std::span(bytes).first(size));

        expectSame(envelope, decoded);
    }

    TEST(EnvelopeCodec, AFullPayloadFitsABlock)
    {
        Envelope envelope = makeEnvelope(Destination::ToNode(UINT64_MAX), PAYLOAD_SIZE);
        envelope.source = UINT64_MAX;
        envelope.messageId = UINT32_MAX;
        std::array<std::uint8_t, BLOCK_SIZE> bytes{};

        const std::size_t size = codec::encodeEnvelope(envelope, bytes);

        ASSERT_GT(size, 0U);
        EXPECT_LE(size + 2, BLOCK_SIZE);
        const auto decoded = codec::decodeEnvelope(std::span(bytes).first(size));
        expectSame(envelope, decoded);
    }

    TEST(EnvelopeCodec, RejectsRandomBytesWithoutCrashing)
    {
        // NOLINTNEXTLINE(cert-msc32-c,cert-msc51-cpp): a fixed seed, so that a run is reproducible
        std::mt19937 generator(FIXED_SEED);
        std::array<std::uint8_t, BLOCK_SIZE> bytes{};

        for (int round = 0; round < RANDOM_BUFFERS; ++round)
        {
            const std::size_t size = generator() % (bytes.size() + 1);
            for (std::size_t i = 0; i < size; ++i)
            {
                bytes[i] = static_cast<std::uint8_t>(generator());
            }
            const auto decoded = codec::decodeEnvelope(std::span(bytes).first(size));
            if (decoded.has_value())
            {
                EXPECT_LE(decoded.value().payloadSize, PAYLOAD_SIZE);
            }
        }
    }

} // namespace
} // namespace quadrille::datalink
