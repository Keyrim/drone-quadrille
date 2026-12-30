#include "datalink/services/framing_decoder.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/utilities/crc16.hpp"
#include "datalink/utilities/stream_frame.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>

namespace quadrille::datalink
{

namespace
{
    constexpr std::uint8_t DELIMITER = 0x00;
    constexpr std::uint8_t FULL_GROUP = 0xFF;
    constexpr unsigned BYTE_SHIFT = 8;
} // namespace

FramingDecoder::FramingDecoder(std::span<std::uint8_t> buffer)
    : m_buffer(buffer)
{
    assert(buffer.size() >= DECODER_BUFFER_SIZE);
}

TransportCounters FramingDecoder::counters() const
{
    return m_counters;
}

void FramingDecoder::reset()
{
    m_length = 0;
    m_groupLeft = 0;
    m_lastCode = 0;
    m_started = false;
    m_oversize = false;
}

void FramingDecoder::takeRaw(std::size_t size, std::span<std::uint8_t> place)
{
    assert(place.empty() || place.size() == size);
    m_rawLeft = size;
    m_rawPlace = place;
}

bool FramingDecoder::isTakingRaw() const
{
    return m_rawLeft != 0;
}

void FramingDecoder::abandonRaw()
{
    m_rawLeft = 0;
    m_rawPlace = {};
}

std::size_t FramingDecoder::copyRaw(std::span<const std::uint8_t> bytes)
{
    const std::size_t count = std::min(bytes.size(), m_rawLeft);
    if (!m_rawPlace.empty())
    {
        std::memcpy(m_rawPlace.data(), bytes.data(), count);
        m_rawPlace = m_rawPlace.subspan(count);
    }
    m_rawLeft -= count;
    return count;
}

std::optional<std::span<const std::uint8_t>> FramingDecoder::push(std::uint8_t byte)
{
    if (byte == DELIMITER)
    {
        return endFrame();
    }
    m_started = true;
    if (m_oversize)
    {
        return std::nullopt;
    }

    if (m_groupLeft > 0)
    {
        m_buffer[m_length++] = byte;
        --m_groupLeft;
        return std::nullopt;
    }

    // A code byte opens a group. Between two groups of an encoded frame there is a zero, unless the
    // first of them was full (code 0xFF), which carries none.
    const bool firstGroup = (m_lastCode == 0);
    const std::size_t needed = (!firstGroup && m_lastCode != FULL_GROUP ? 1U : 0U) + byte - 1U;
    if (m_length + needed > m_buffer.size())
    {
        m_oversize = true;
        return std::nullopt;
    }
    if (!firstGroup && m_lastCode != FULL_GROUP)
    {
        m_buffer[m_length++] = 0x00;
    }
    m_lastCode = byte;
    m_groupLeft = static_cast<std::size_t>(byte) - 1U;
    return std::nullopt;
}

std::optional<std::span<const std::uint8_t>> FramingDecoder::endFrame()
{
    const bool started = m_started;
    const bool oversize = m_oversize;
    const bool truncated = m_groupLeft > 0;
    const std::size_t length = m_length;
    reset();

    if (!started)
    {
        return std::nullopt; // two delimiters in a row
    }
    if (oversize)
    {
        ++m_counters.droppedOversize;
        return std::nullopt;
    }
    if (truncated)
    {
        ++m_counters.droppedCobs;
        return std::nullopt;
    }
    if (length < framing::CRC_SIZE)
    {
        ++m_counters.droppedCrc;
        return std::nullopt;
    }

    const std::span<const std::uint8_t> frame(m_buffer.data(), length - framing::CRC_SIZE);
    const auto received = static_cast<std::uint16_t>(
        (static_cast<unsigned>(m_buffer[length - 2]) << BYTE_SHIFT) | m_buffer[length - 1]);
    if (checksum::crc16CcittFalse(frame) != received)
    {
        ++m_counters.droppedCrc;
        return std::nullopt;
    }
    return frame;
}

} // namespace quadrille::datalink
