#include "datalink/services/bulk_receive_stream.hpp"

#include "act_os/clock.hpp"
#include "datalink/constants/bulk_constants.hpp"
#include "datalink/models/bulk_ack.hpp"
#include "datalink/models/bulk_header.hpp"
#include "datalink/services/sequence_window.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/utilities/bulk_codec.hpp"

#include <cstdint>

namespace quadrille::datalink
{
// A sender keeps BULK_WINDOW: its receiver tells as many numbers apart.
static_assert(BULK_WINDOW == SequenceWindow::SIZE);

namespace
{
    constexpr std::uint32_t SEQUENCE_MASK = (1U << BULK_SEQUENCE_BITS) - 1U;
} // namespace

void BulkReceiveStream::open(NodeId origin, std::uint32_t start)
{
    *this = BulkReceiveStream{};
    used = true;
    m_origin = origin;
    m_start = start;
}

bool BulkReceiveStream::isOf(NodeId origin, std::uint32_t start) const
{
    return used && m_origin == origin && m_start == start;
}

BulkReceiveStream::TakeResult BulkReceiveStream::take(const BulkHeader &header,
                                                      act::os::Clock::time_point now)
{
    lastHeard = now;
    if (unacked == 0)
    {
        firstUnacked = now;
    }
    ++unacked;
    const std::uint32_t oldest = (header.sequence - header.behind) & SEQUENCE_MASK;
    if (!m_isNumbered)
    {
        m_isNumbered = true;
        m_next = oldest;
    }
    // The sender holds nothing before `oldest`: what did not come is given up.
    const std::int32_t passed = codec::bulkDistance(oldest, m_next);
    if (passed > 0)
    {
        const SequenceWindow::Skip skip = m_window.skip(static_cast<std::uint32_t>(passed));
        m_missing += skip.missing;
        m_next = (m_next + skip.moved) & SEQUENCE_MASK;
    }
    const std::int32_t ahead = codec::bulkDistance(header.sequence, m_next);
    switch (m_window.placeOf(ahead))
    {
        case SequenceWindow::Place::NEW:
            m_next = (m_next + m_window.take(ahead)) & SEQUENCE_MASK;
            return TakeResult::NEW;
        case SequenceWindow::Place::DUPLICATE:
            return TakeResult::DUPLICATE;
        case SequenceWindow::Place::TOO_FAR:
            break;
    }
    return TakeResult::TOO_FAR;
}

std::uint32_t BulkReceiveStream::takeMissing()
{
    const std::uint32_t missing = m_missing;
    m_missing = 0;
    return missing;
}

BulkAck BulkReceiveStream::ack() const
{
    return {.origin = m_origin,
            .start = m_start,
            .next = m_next,
            .above = m_window.above(),
            .room = 0};
}

} // namespace quadrille::datalink
