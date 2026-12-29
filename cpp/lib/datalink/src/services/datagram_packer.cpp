#include "datalink/services/datagram_packer.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/datagram_frame.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

DatagramPacker::DatagramPacker(std::size_t size)
    : m_limit(std::clamp<std::size_t>(size, ONE_FRAME_DATAGRAM_SIZE, UDP_DATAGRAM_SIZE))
{
    // The clamp keeps the buffer safe where the asserts are off; a size out of range is a bug.
    assert(size >= ONE_FRAME_DATAGRAM_SIZE && size <= UDP_DATAGRAM_SIZE);
}

bool DatagramPacker::fits(Neighbour to, std::size_t frameSize) const
{
    if (empty())
    {
        return 1 + 1 + frameSize <= m_limit;
    }
    // One frame per datagram at this size, a small one too, though the bytes would have room.
    if (m_limit == ONE_FRAME_DATAGRAM_SIZE)
    {
        return false;
    }
    return to == m_destination && m_used + 1 + frameSize <= m_limit;
}

void DatagramPacker::append(Neighbour to, std::span<const std::uint8_t> frame)
{
    assert(!frame.empty() && frame.size() <= FRAME_SIZE);
    assert(fits(to, frame.size()));
    if (empty())
    {
        m_buffer[0] = framing::DATAGRAM_FORMAT;
        m_used = 1;
        m_destination = to;
    }
    m_buffer[m_used] = static_cast<std::uint8_t>(frame.size());
    std::ranges::copy(frame, std::span(m_buffer).subspan(m_used + 1).begin());
    m_used += 1 + frame.size();
    ++m_frames;
}

bool DatagramPacker::empty() const
{
    return m_frames == 0;
}

Neighbour DatagramPacker::destination() const
{
    return m_destination;
}

std::size_t DatagramPacker::frames() const
{
    return m_frames;
}

std::span<const std::uint8_t> DatagramPacker::bytes() const
{
    return std::span<const std::uint8_t>(m_buffer).first(m_used);
}

void DatagramPacker::clear()
{
    m_used = 0;
    m_frames = 0;
}

} // namespace quadrille::datalink
