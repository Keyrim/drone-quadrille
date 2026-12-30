#include "datalink/utilities/stream_frame.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/utilities/crc16.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink::framing
{

namespace
{
    constexpr std::uint8_t FULL_GROUP = 0xFF;
    constexpr unsigned BYTE_SHIFT = 8;
    constexpr std::uint8_t BYTE_MASK = 0xFF;

    /** The bytes to encode: the frame, then the CRC big-endian. */
    std::uint8_t byteAt(std::span<const std::uint8_t> frame, std::uint16_t crc, std::size_t index)
    {
        if (index < frame.size())
        {
            return frame[index];
        }
        return index == frame.size() ? static_cast<std::uint8_t>(crc >> BYTE_SHIFT)
                                     : static_cast<std::uint8_t>(crc & BYTE_MASK);
    }
} // namespace

std::size_t encodeStreamFrame(std::span<const std::uint8_t> frame, std::span<std::uint8_t> out)
{
    if (frame.size() > FRAME_SIZE)
    {
        return 0;
    }
    const std::size_t payloadSize = frame.size() + CRC_SIZE;
    if (out.size() < payloadSize + cobsOverhead(payloadSize) + 1)
    {
        return 0;
    }

    const std::uint16_t crc = checksum::crc16CcittFalse(frame);
    std::size_t codeAt = 0;
    std::size_t size = 1;
    std::uint8_t code = 1;
    for (std::size_t i = 0; i < payloadSize; ++i)
    {
        if (code == FULL_GROUP)
        {
            // A full group ends; the next one opens only when a byte follows it.
            out[codeAt] = code;
            codeAt = size++;
            code = 1;
        }
        const std::uint8_t byte = byteAt(frame, crc, i);
        if (byte == 0)
        {
            out[codeAt] = code;
            codeAt = size++;
            code = 1;
        }
        else
        {
            out[size++] = byte;
            ++code;
        }
    }
    out[codeAt] = code;
    out[size++] = 0x00;
    return size;
}

std::size_t encodeStreamFrameBeforeRaw(std::span<const std::uint8_t> frame,
                                       std::span<std::uint8_t> out)
{
    if (out.empty())
    {
        return 0;
    }
    out.front() = 0x00;
    const std::size_t size = encodeStreamFrame(frame, out.subspan(1));
    return size == 0 ? 0 : size + 1;
}

} // namespace quadrille::datalink::framing
