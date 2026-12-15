#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadrille::rc
{

/** @brief The number of channels of an iBUS frame */
inline constexpr std::size_t CHANNEL_COUNT{14};

/** @brief The channels of a frame, in microseconds, channel 1 first (index 0) */
using RcChannels = std::array<std::uint16_t, CHANNEL_COUNT>;

} // namespace quadrille::rc
