#include "datalink/services/bulk_receive_stream.hpp"

#include "act_os/clock.hpp"
#include "datalink/constants/bulk_constants.hpp"
#include "datalink/models/bulk_ack.hpp"
#include "datalink/models/bulk_header.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/utilities/bulk_codec.hpp"

#include <bit>
#include <cstdint>

namespace quadrille::datalink
{
namespace
{
    constexpr std::uint32_t SEQUENCE_MASK = (1U << BULK_SEQUENCE_BITS) - 1U;
    constexpr std::int32_t ABOVE_BITS = 64;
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
    if (passed > ABOVE_BITS)
    {
        m_missing +=
            static_cast<std::uint32_t>(passed) - static_cast<std::uint32_t>(std::popcount(m_above));
        m_next = oldest;
        m_above = 0;
    }
    while (codec::bulkDistance(oldest, m_next) > 0)
    {
        ++m_missing;
        step();
    }
    // `behind` is on 8 bits, but a lane holds MAX_BULK_SLOTS blocks: a number past the bitmap is
    // not one of a lane.
    const std::int32_t ahead = codec::bulkDistance(header.sequence, m_next);
    if (ahead < 0 || ahead > ABOVE_BITS)
    {
        return TakeResult::DUPLICATE;
    }
    if (ahead == 0)
    {
        step();
        return TakeResult::NEW;
    }
    const std::uint64_t bit = std::uint64_t{1} << static_cast<unsigned>(ahead - 1);
    if ((m_above & bit) != 0U)
    {
        return TakeResult::DUPLICATE;
    }
    m_above |= bit;
    return TakeResult::NEW;
}

std::uint32_t BulkReceiveStream::takeMissing()
{
    const std::uint32_t missing = m_missing;
    m_missing = 0;
    return missing;
}

BulkAck BulkReceiveStream::ack() const
{
    return {.origin = m_origin, .start = m_start, .next = m_next, .above = m_above, .room = 0};
}

void BulkReceiveStream::step()
{
    bool isNextReceived = true;
    while (isNextReceived)
    {
        m_next = (m_next + 1U) & SEQUENCE_MASK;
        isNextReceived = (m_above & 1U) != 0U;
        m_above >>= 1U;
    }
}

} // namespace quadrille::datalink
