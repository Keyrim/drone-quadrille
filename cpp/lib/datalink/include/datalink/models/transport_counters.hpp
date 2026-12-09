#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/** @brief What a transport dropped or lost before it gave a block, since it started */
struct TransportCounters
{
    std::uint32_t droppedCobs{};     ///< Frames whose COBS decoding failed
    std::uint32_t droppedCrc{};      ///< Frames whose CRC did not match
    std::uint32_t droppedOversize{}; ///< Frames longer than a block
    std::uint32_t lostBytes{};  ///< Times bytes were lost, where the link can tell it: a FIFO or a
                                ///< ring full, an overrun
    std::uint32_t lineErrors{}; ///< Framing, noise and parity errors
};

} // namespace quadrille::datalink
