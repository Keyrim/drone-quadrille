#pragma once

#include "rc/models/rc_channels.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadrille::rc::tests
{

/** @brief The size of an iBUS frame */
inline constexpr std::size_t FRAME_BYTES{32};

// NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the bytes of the
// iBUS frame, written as the protocol gives them, and the microseconds of the channels

/**
 * @brief A valid iBUS frame
 * @param channels The 14 channels, each written as given in 2 bytes, low byte first
 * @return 0x20, 0x40, the channels, then the checksum: 0xFFFF minus the sum of the 30 bytes
 */
inline std::array<std::uint8_t, FRAME_BYTES> frameOf(const RcChannels &channels)
{
    std::array<std::uint8_t, FRAME_BYTES> frame{};
    frame.at(0) = 0x20;
    frame.at(1) = 0x40;
    std::uint16_t sum{0xFFFF};
    for (std::size_t i = 0; i < CHANNEL_COUNT; ++i)
    {
        frame.at(2 + (2 * i)) = static_cast<std::uint8_t>(channels.at(i) & 0xFF);
        frame.at(3 + (2 * i)) = static_cast<std::uint8_t>(channels.at(i) >> 8);
    }
    for (std::size_t i = 0; i < FRAME_BYTES - 2; ++i)
    {
        sum = static_cast<std::uint16_t>(sum - frame.at(i));
    }
    frame.at(30) = static_cast<std::uint8_t>(sum & 0xFF);
    frame.at(31) = static_cast<std::uint8_t>(sum >> 8);
    return frame;
}

/**
 * @brief Channels that differ from each other, and from those of another first value
 * @param first The first channel, in microseconds
 * @return first, then each channel 7 microseconds above the one before
 */
inline RcChannels sampleChannels(std::uint16_t first)
{
    RcChannels channels{};
    for (std::size_t i = 0; i < channels.size(); ++i)
    {
        channels.at(i) = static_cast<std::uint16_t>(first + (7 * i));
    }
    return channels;
}

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace quadrille::rc::tests
