#include "datalink/services/reliable_receive_streams.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/models/reliable_record_view.hpp"
#include "datalink/services/sequence_window.hpp"
#include "datalink/types/node_id.hpp"

#include <act_os/clock.hpp>

#include <algorithm>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

// The window of a stream follows the records a sender offers.
static_assert(RELIABLE_WINDOW == SequenceWindow::SIZE);

namespace
{

    /** @brief How far a record is from the first one its stream has not taken, upTo + 1 */
    std::int64_t aheadOf(const ReliableReceiveState &state, std::uint32_t number)
    {
        return std::int64_t{number} - state.upTo - 1;
    }

} // namespace

ReliableReceiveStreams::ReliableReceiveStreams(std::span<ReliableReceiveState> states)
    : m_states(states)
{
    std::ranges::fill(m_states, ReliableReceiveState{});
}

ReliableReceiveStreams::Accept ReliableReceiveStreams::accept(NodeId source,
                                                              const ReliableRecordView &record)
{
    ReliableReceiveState *state = findOfType(source, record.messageId);
    if (state == nullptr)
    {
        const auto free =
            std::ranges::find_if(m_states, [](const ReliableReceiveState &s) { return !s.used; });
        if (free == m_states.end())
        {
            ++m_counters.receiversFull;
            return Accept::NO_PLACE;
        }
        state = &*free;
    }
    if (!state->used || state->senderStart != record.senderStart)
    {
        // No history of this start: every record the sender holds is new
        *state = ReliableReceiveState{
            .used = true,
            .source = source,
            .senderStart = record.senderStart,
            .messageId = record.messageId,
            .upTo = record.oldestHeld > 0 ? record.oldestHeld - 1 : 0,
            .window = {},
            .ackDue = false,
            .lastAck = std::nullopt,
        };
    }
    else if (record.oldestHeld > 0 && record.oldestHeld - 1 > state->upTo)
    {
        // The sender freed every record below oldestHeld: an ack of an older stream covered
        // them, and they never come again. The window moves up to it, never back.
        state->upTo += state->window.skip(record.oldestHeld - 1 - state->upTo).moved;
    }

    switch (state->window.placeOf(aheadOf(*state, record.number)))
    {
        case SequenceWindow::Place::NEW:
            return Accept::DELIVER;
        case SequenceWindow::Place::DUPLICATE:
            return Accept::DUPLICATE;
        case SequenceWindow::Place::TOO_FAR:
            break;
    }
    ++m_counters.droppedTooFar;
    return Accept::TOO_FAR;
}

void ReliableReceiveStreams::markTaken(NodeId source,
                                       const ReliableRecordView &record,
                                       act::os::Clock::time_point /*now*/)
{
    ReliableReceiveState *state = findOfRecord(source, record);
    if (state == nullptr)
    {
        return;
    }
    // A record taken already, but still above upTo, is acknowledged again; one below, or too far,
    // does nothing.
    const std::int64_t ahead = aheadOf(*state, record.number);
    if (ahead < 0 || state->window.placeOf(ahead) == SequenceWindow::Place::TOO_FAR)
    {
        return;
    }
    state->upTo += state->window.take(ahead);
    state->ackDue = true;
}

void ReliableReceiveStreams::markDuplicate(NodeId source,
                                           const ReliableRecordView &record,
                                           act::os::Clock::time_point /*now*/)
{
    ReliableReceiveState *state = findOfRecord(source, record);
    if (state != nullptr)
    {
        state->ackDue = true;
    }
}

void ReliableReceiveStreams::forget(NodeId source)
{
    for (ReliableReceiveState &state : m_states)
    {
        if (state.used && state.source == source)
        {
            state = ReliableReceiveState{};
        }
    }
}

ReliableCounters ReliableReceiveStreams::counters() const
{
    return m_counters;
}

ReliableReceiveState *ReliableReceiveStreams::findOfType(NodeId source, std::uint32_t messageId)
{
    const auto found =
        std::ranges::find_if(m_states, [source, messageId](const ReliableReceiveState &s) {
            return s.used && s.source == source && s.messageId == messageId;
        });
    return found == m_states.end() ? nullptr : &*found;
}

ReliableReceiveState *ReliableReceiveStreams::findOfRecord(NodeId source,
                                                           const ReliableRecordView &record)
{
    const auto found =
        std::ranges::find_if(m_states, [source, &record](const ReliableReceiveState &s) {
            return s.used && s.source == source && s.messageId == record.messageId &&
                   s.senderStart == record.senderStart;
        });
    return found == m_states.end() ? nullptr : &*found;
}

} // namespace quadrille::datalink
