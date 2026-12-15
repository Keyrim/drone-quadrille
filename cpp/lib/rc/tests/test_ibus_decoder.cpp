#include "ibus_frames.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/services/ibus_decoder.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace quadrille::rc
{

// NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): microseconds and
// bytes of the frames, written as the radio and the iBUS protocol give them

namespace
{

    /** What a decoder gave */
    struct Outcome
    {
        std::vector<RcChannels> frames;
        int dropped{0};
    };

    Outcome feedAll(IbusDecoder &decoder, std::span<const std::uint8_t> bytes)
    {
        Outcome outcome;
        decoder.feed(
            bytes,
            [&outcome](const RcChannels &channels) { outcome.frames.push_back(channels); },
            [&outcome]() { ++outcome.dropped; });
        return outcome;
    }

    RcChannels sampleChannels(std::uint16_t first)
    {
        RcChannels channels{};
        for (std::size_t i = 0; i < channels.size(); ++i)
        {
            channels.at(i) = static_cast<std::uint16_t>(first + (7 * i));
        }
        return channels;
    }

    /** Filler with no 0x20 and no 0x40 */
    constexpr std::array<std::uint8_t, 10> FILLER{
        0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A};

} // namespace

TEST(IbusDecoder, AValidFrameIsFound)
{
    IbusDecoder decoder;
    const RcChannels channels = sampleChannels(1000);
    const auto frame = tests::frameOf(channels);
    const Outcome outcome = feedAll(decoder, frame);
    ASSERT_EQ(outcome.frames.size(), 1U);
    EXPECT_EQ(outcome.frames.at(0), channels);
    EXPECT_EQ(outcome.dropped, 0);
    EXPECT_EQ(decoder.skippedBytes(), 0U);
}

TEST(IbusDecoder, AWrongChecksumIsDropped)
{
    IbusDecoder decoder;
    auto frame = tests::frameOf(sampleChannels(1000));
    frame.at(31) = static_cast<std::uint8_t>(frame.at(31) ^ 0x01);
    const Outcome outcome = feedAll(decoder, frame);
    EXPECT_TRUE(outcome.frames.empty());
    EXPECT_EQ(outcome.dropped, 1);
}

TEST(IbusDecoder, GarbageBeforeAFrameIsSkipped)
{
    IbusDecoder decoder;
    const RcChannels channels = sampleChannels(1100);
    std::vector<std::uint8_t> bytes{0x01, 0x02, 0x03, 0x04, 0x05};
    const auto frame = tests::frameOf(channels);
    bytes.insert(bytes.end(), frame.begin(), frame.end());
    const Outcome outcome = feedAll(decoder, bytes);
    ASSERT_EQ(outcome.frames.size(), 1U);
    EXPECT_EQ(outcome.frames.at(0), channels);
    EXPECT_EQ(decoder.skippedBytes(), 5U);
}

TEST(IbusDecoder, AFrameSplitInTwoFeedsIsFound)
{
    const RcChannels channels = sampleChannels(1200);
    const auto frame = tests::frameOf(channels);
    for (std::size_t cut = 1; cut < frame.size(); ++cut)
    {
        IbusDecoder decoder;
        const std::span<const std::uint8_t> all{frame};
        const Outcome first = feedAll(decoder, all.first(cut));
        EXPECT_TRUE(first.frames.empty()) << "cut " << cut;
        const Outcome second = feedAll(decoder, all.subspan(cut));
        ASSERT_EQ(second.frames.size(), 1U) << "cut " << cut;
        EXPECT_EQ(second.frames.at(0), channels) << "cut " << cut;
        EXPECT_EQ(decoder.skippedBytes(), 0U) << "cut " << cut;
    }
}

TEST(IbusDecoder, TwoFramesInOneFeedAreBothFound)
{
    IbusDecoder decoder;
    const RcChannels first = sampleChannels(1000);
    const RcChannels second = sampleChannels(1300);
    std::vector<std::uint8_t> bytes;
    for (const auto &channels : {first, second})
    {
        const auto frame = tests::frameOf(channels);
        bytes.insert(bytes.end(), frame.begin(), frame.end());
    }
    const Outcome outcome = feedAll(decoder, bytes);
    ASSERT_EQ(outcome.frames.size(), 2U);
    EXPECT_EQ(outcome.frames.at(0), first);
    EXPECT_EQ(outcome.frames.at(1), second);
    EXPECT_EQ(outcome.dropped, 0);
}

TEST(IbusDecoder, AFalseHeaderDoesNotHideTheNextFrame)
{
    IbusDecoder decoder;
    const RcChannels channels = sampleChannels(1400);
    std::vector<std::uint8_t> bytes{0x20, 0x40};
    bytes.insert(bytes.end(), FILLER.begin(), FILLER.end());
    const auto frame = tests::frameOf(channels);
    bytes.insert(bytes.end(), frame.begin(), frame.end());
    const Outcome outcome = feedAll(decoder, bytes);
    EXPECT_EQ(outcome.dropped, 1);
    ASSERT_EQ(outcome.frames.size(), 1U);
    EXPECT_EQ(outcome.frames.at(0), channels);
    EXPECT_EQ(decoder.skippedBytes(), 0U);
}

TEST(IbusDecoder, TheBytesOfADroppedFrameAreNotSkipped)
{
    IbusDecoder decoder;
    const RcChannels channels = sampleChannels(1500);
    std::vector<std::uint8_t> bytes{0x01, 0x02, 0x03};
    auto bad = tests::frameOf(sampleChannels(1000));
    bad.at(31) = static_cast<std::uint8_t>(bad.at(31) ^ 0x01);
    bytes.insert(bytes.end(), bad.begin(), bad.end());
    bytes.insert(bytes.end(), {0x04, 0x05, 0x06, 0x07});
    const auto good = tests::frameOf(channels);
    bytes.insert(bytes.end(), good.begin(), good.end());
    const Outcome outcome = feedAll(decoder, bytes);
    EXPECT_EQ(outcome.dropped, 1);
    ASSERT_EQ(outcome.frames.size(), 1U);
    EXPECT_EQ(outcome.frames.at(0), channels);
    EXPECT_EQ(decoder.skippedBytes(), 7U);
}

TEST(IbusDecoder, TheHighFourBitsAreIgnored)
{
    IbusDecoder decoder;
    const RcChannels channels = sampleChannels(1000);
    RcChannels sent = channels;
    for (std::size_t i = 0; i < sent.size(); ++i)
    {
        sent.at(i) = static_cast<std::uint16_t>(sent.at(i) | ((i % 15 + 1) << 12));
    }
    const auto frame = tests::frameOf(sent);
    const Outcome outcome = feedAll(decoder, frame);
    ASSERT_EQ(outcome.frames.size(), 1U);
    EXPECT_EQ(outcome.frames.at(0), channels);
    EXPECT_EQ(outcome.dropped, 0);
}

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace quadrille::rc
