#include "uart/services/send_queue.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::uart
{

SendQueue::SendQueue(std::span<std::uint8_t> ring)
    : m_ring(ring)
{
}

bool SendQueue::push(std::span<const std::uint8_t> bytes)
{
    if (!m_ring.push(bytes))
    {
        return false;
    }
    m_pushed += static_cast<std::uint32_t>(bytes.size());
    return true;
}

bool SendQueue::pushInPlace(std::span<const std::uint8_t> head, std::span<const std::uint8_t> run)
{
    if (run.empty() || m_inPlaceCount == MAX_IN_PLACE || !push(head))
    {
        return false;
    }
    m_inPlace.at((m_firstInPlace + m_inPlaceCount) % MAX_IN_PLACE) =
        InPlace{.bytes = run, .after = m_pushed};
    ++m_inPlaceCount;
    return true;
}

std::span<const std::uint8_t> SendQueue::run() const
{
    if (isInPlaceNext())
    {
        return m_inPlace.at(m_firstInPlace).bytes;
    }
    const std::span<const std::uint8_t> copied = m_ring.oldest();
    if (m_inPlaceCount == 0)
    {
        return copied;
    }
    // Up to the run left in place only: the bytes copied after it go after it.
    const std::uint32_t before = m_inPlace.at(m_firstInPlace).after - m_sent;
    return copied.first(std::min<std::size_t>(copied.size(), before));
}

void SendQueue::runSent(std::size_t size)
{
    if (isInPlaceNext())
    {
        m_firstInPlace = (m_firstInPlace + 1) % MAX_IN_PLACE;
        --m_inPlaceCount;
        return;
    }
    m_ring.consume(size);
    m_sent += static_cast<std::uint32_t>(size);
}

void SendQueue::clear()
{
    m_ring.consume(m_ring.size());
    m_inPlaceCount = 0;
    m_sent = m_pushed;
}

bool SendQueue::isInPlaceNext() const
{
    return m_inPlaceCount != 0 && m_inPlace.at(m_firstInPlace).after == m_sent;
}

} // namespace quadrille::uart
