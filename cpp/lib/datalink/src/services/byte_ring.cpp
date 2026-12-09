#include "datalink/services/byte_ring.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

ByteRing::ByteRing(std::span<std::uint8_t> buffer)
    : m_buffer(buffer)
{
}

bool ByteRing::push(std::span<const std::uint8_t> bytes)
{
    if (bytes.size() > room())
    {
        return false;
    }

    const std::size_t tail = (m_head + m_count) % m_buffer.size();
    const std::size_t untilEnd = std::min(bytes.size(), m_buffer.size() - tail);
    std::copy_n(bytes.begin(), untilEnd, m_buffer.begin() + static_cast<std::ptrdiff_t>(tail));
    std::copy(bytes.begin() + static_cast<std::ptrdiff_t>(untilEnd), bytes.end(), m_buffer.begin());
    m_count += bytes.size();
    return true;
}

std::span<const std::uint8_t> ByteRing::oldest() const
{
    return m_buffer.subspan(m_head, std::min(m_count, m_buffer.size() - m_head));
}

void ByteRing::consume(std::size_t count)
{
    count = std::min(count, m_count);
    m_count -= count;
    m_head = (m_head + count) % m_buffer.size();
}

std::size_t ByteRing::size() const
{
    return m_count;
}

std::size_t ByteRing::room() const
{
    return m_buffer.size() - m_count;
}

} // namespace quadrille::datalink
