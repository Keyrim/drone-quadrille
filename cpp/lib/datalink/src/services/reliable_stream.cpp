#include "datalink/services/reliable_stream.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_record_slot.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <span>

namespace quadrille::datalink
{

ReliableStream::ReliableStream(std::uint32_t messageId,
                               std::uint32_t ownStart,
                               std::span<ReliableRecordSlot> slots)
    : m_messageId(messageId),
      m_ownStart(ownStart),
      m_slots(slots)
{
    std::ranges::fill(m_slots, ReliableRecordSlot{});
}

ReliableStream::PushResult ReliableStream::push(std::span<const std::uint8_t> payload)
{
    if (payload.size() > RELIABLE_PAYLOAD_SIZE)
    {
        return PushResult::TOO_LARGE;
    }
    if (m_next - m_oldest >= m_slots.size())
    {
        ++m_counters.refusedFull;
        return PushResult::FULL;
    }
    ReliableRecordSlot &slot = slotOf(m_next);
    slot.used = true;
    slot.sent = false;
    slot.number = m_next;
    std::ranges::copy(payload, slot.payload.begin());
    slot.size = payload.size();
    ++m_next;
    return PushResult::OK;
}

void ReliableStream::onAck(std::uint32_t senderStart, std::uint32_t upTo, std::uint64_t above)
{
    if (senderStart != m_ownStart)
    {
        return;
    }
    // Every record held up to upTo: the loop is bounded by the records held, whatever upTo is
    for (std::uint32_t number = m_oldest; number != m_next && number <= upTo; ++number)
    {
        release(number);
    }
    // Bit i covers upTo + 1 + i, computed on 64 bits so that no number wraps
    for (int bit = 0; bit < std::numeric_limits<std::uint64_t>::digits; ++bit)
    {
        const std::uint64_t number = std::uint64_t{upTo} + 1 + static_cast<std::uint64_t>(bit);
        if (((above >> bit) & 1U) != 0 && number < m_next)
        {
            release(static_cast<std::uint32_t>(number));
        }
    }
    while (m_oldest != m_next && !slotOf(m_oldest).used)
    {
        ++m_oldest;
    }
}

void ReliableStream::onTargetAppeared()
{
    for (ReliableRecordSlot &slot : m_slots)
    {
        slot.sent = false;
    }
}

std::uint32_t ReliableStream::messageId() const
{
    return m_messageId;
}

ReliableCounters ReliableStream::counters() const
{
    return m_counters;
}

ReliableRecordSlot &ReliableStream::slotOf(std::uint32_t number)
{
    return m_slots[number % m_slots.size()];
}

void ReliableStream::release(std::uint32_t number)
{
    if (number < m_oldest || number >= m_next)
    {
        return;
    }
    ReliableRecordSlot &slot = slotOf(number);
    if (slot.number == number)
    {
        slot.used = false;
    }
}

} // namespace quadrille::datalink
