#pragma once

#include "datalink/constants/datalink_constants.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink::framing
{

/** @brief The CRC bytes that follow a frame inside its encoded form */
constexpr std::size_t CRC_SIZE = 2;

/** @brief The most data bytes of a COBS group; a group of 255 bytes is a code of 0xFF and them */
constexpr std::size_t COBS_GROUP_DATA_MAX = 254;

/** @brief The most bytes COBS adds to n bytes: one code byte per started group of 254 */
constexpr std::size_t cobsOverhead(std::size_t size)
{
    return (size + COBS_GROUP_DATA_MAX - 1) / COBS_GROUP_DATA_MAX;
}

/** @brief The size of the largest encoded frame, delimiter included: a frame of FRAME_SIZE, its
 *         CRC, COBS and the 0x00 that ends it */
constexpr std::size_t STREAM_FRAME_SIZE =
    FRAME_SIZE + CRC_SIZE + cobsOverhead(FRAME_SIZE + CRC_SIZE) + 1;

/**
 * @brief Encodes a frame for a byte stream: COBS(frame || CRC16 big-endian) || 0x00
 * @param frame The frame, at most FRAME_SIZE bytes
 * @param out Where the encoded frame is written; it must hold the worst case of the size of the
 *            frame (STREAM_FRAME_SIZE for a frame of FRAME_SIZE)
 * @return The bytes written, delimiter included; 0 when out is too small or the frame is longer
 *         than FRAME_SIZE
 */
[[nodiscard]] std::size_t encodeStreamFrame(std::span<const std::uint8_t> frame,
                                            std::span<std::uint8_t> out);

/**
 * @brief Encodes a frame that announces raw bytes after it (FramingDecoder::takeRaw()): 0x00, then
 *        the frame as encodeStreamFrame() encodes it
 *
 * Raw bytes end with no delimiter. Once they are misread, after an encoded frame damaged or a byte
 * lost, the first 0x00 ends what the decoder made of them, so that this frame is read whole.
 * @param frame The frame, at most FRAME_SIZE bytes
 * @param out Where the bytes are written; it must hold one byte more than encodeStreamFrame() needs
 * @return The bytes written, both delimiters included; 0 when out is too small or the frame is
 *         longer than FRAME_SIZE
 */
[[nodiscard]] std::size_t encodeStreamFrameBeforeRaw(std::span<const std::uint8_t> frame,
                                                     std::span<std::uint8_t> out);

} // namespace quadrille::datalink::framing
