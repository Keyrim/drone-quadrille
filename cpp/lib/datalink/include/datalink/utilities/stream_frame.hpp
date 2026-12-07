#pragma once

#include "datalink/constants/datalink_constants.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink::framing
{

/** @brief The CRC bytes that follow a block inside a frame */
constexpr std::size_t CRC_SIZE = 2;

/** @brief The most data bytes of a COBS group; a group of 255 bytes is a code of 0xFF and them */
constexpr std::size_t COBS_GROUP_DATA_MAX = 254;

/** @brief The most bytes COBS adds to n bytes: one code byte per started group of 254 */
constexpr std::size_t cobsOverhead(std::size_t size)
{
    return (size + COBS_GROUP_DATA_MAX - 1) / COBS_GROUP_DATA_MAX;
}

/** @brief The size of the largest frame, delimiter included: a block of BLOCK_SIZE, its CRC, COBS
 *         and the 0x00 that ends it */
constexpr std::size_t STREAM_FRAME_SIZE =
    BLOCK_SIZE + CRC_SIZE + cobsOverhead(BLOCK_SIZE + CRC_SIZE) + 1;

/**
 * @brief Frames a block for a byte stream: COBS(block || CRC16 big-endian) || 0x00
 * @param block The block, at most BLOCK_SIZE bytes
 * @param out Where the frame is written; it must hold the worst case of the size of the block
 *            (STREAM_FRAME_SIZE for a block of BLOCK_SIZE)
 * @return The bytes written, delimiter included; 0 when out is too small or the block is longer
 *         than BLOCK_SIZE
 */
[[nodiscard]] std::size_t encodeStreamFrame(std::span<const std::uint8_t> block,
                                            std::span<std::uint8_t> out);

} // namespace quadrille::datalink::framing
