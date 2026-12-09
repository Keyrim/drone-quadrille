#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/** @brief What a transport dropped before it gave a block, since it started */
struct TransportCounters
{
    std::uint32_t droppedCobs{};     ///< Frames whose COBS decoding failed
    std::uint32_t droppedCrc{};      ///< Frames whose CRC did not match
    std::uint32_t droppedOversize{}; ///< Frames longer than a block
};

} // namespace quadrille::datalink
