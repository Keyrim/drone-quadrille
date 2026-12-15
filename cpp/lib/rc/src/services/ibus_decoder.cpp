#include "rc/services/ibus_decoder.hpp"

#include "rc/models/rc_channels.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadrille::rc
{

namespace
{

    constexpr std::size_t CHANNELS_OFFSET{2};
    constexpr std::size_t CHECKSUM_OFFSET{30};
    constexpr std::uint16_t CHANNEL_MASK{0x0FFF};
    constexpr unsigned BYTE_BITS{8};
    constexpr std::uint16_t CHECKSUM_BASE{0xFFFF};

    std::uint16_t wordAt(const std::array<std::uint8_t, IbusDecoder::FRAME_SIZE> &frame,
                         std::size_t offset)
    {
        return static_cast<std::uint16_t>(frame.at(offset) | (frame.at(offset + 1) << BYTE_BITS));
    }

} // namespace

std::uint32_t IbusDecoder::skippedBytes() const
{
    return m_skipped;
}

void IbusDecoder::push(std::uint8_t byte)
{
    m_frame.at(m_size) = byte;
    ++m_size;
}

void IbusDecoder::dropFirst()
{
    for (std::size_t i = 1; i < m_size; ++i)
    {
        m_frame.at(i - 1) = m_frame.at(i);
    }
    --m_size;
    if (m_covered > 0)
    {
        --m_covered;
    }
}

bool IbusDecoder::checksumIsRight() const
{
    std::uint16_t sum{CHECKSUM_BASE};
    for (std::size_t i = 0; i < CHECKSUM_OFFSET; ++i)
    {
        sum = static_cast<std::uint16_t>(sum - m_frame.at(i));
    }
    return sum == wordAt(m_frame, CHECKSUM_OFFSET);
}

bool IbusDecoder::settle()
{
    while (m_size > 0)
    {
        if (m_frame.at(0) != HEADER_0 || (m_size >= 2 && m_frame.at(1) != HEADER_1))
        {
            // Not the start of a frame: it is skipped, the next byte may start one.
            if (m_covered == 0)
            {
                ++m_skipped;
            }
            dropFirst();
            continue;
        }
        if (m_size < FRAME_SIZE)
        {
            return false;
        }
        if (checksumIsRight())
        {
            for (std::size_t i = 0; i < CHANNEL_COUNT; ++i)
            {
                m_channels.at(i) = wordAt(m_frame, CHANNELS_OFFSET + (2 * i)) & CHANNEL_MASK;
            }
            m_size = 0;
            m_covered = 0;
            m_hasFrame = true;
        }
        else
        {
            // A false header: search again after its first byte, a real frame may start inside.
            dropFirst();
            m_covered = m_size; // the 31 bytes left are of the dropped frame, not skipped bytes
            m_hasFrame = false;
        }
        return true;
    }
    return false;
}

} // namespace quadrille::rc
