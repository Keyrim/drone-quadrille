#include "datalink/services/ground_receive_streams.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/ground_counters.hpp"
#include "datalink/models/ground_receive_state.hpp"
#include "datalink/models/ground_record_view.hpp"
#include "datalink/types/node_id.hpp"
#include "time/types/clocks.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

namespace quadrille::datalink
{

// A record of the window is a bit of the bitmap of its stream
static_assert(GROUND_WINDOW <= std::numeric_limits<std::uint64_t>::digits,
              "the bitmap of a stream must cover GROUND_WINDOW records");

namespace
{

    /** @brief Moves upTo over every record taken right above it */
    void slide(GroundReceiveState &state)
    {
        while ((state.above & 1U) != 0)
        {
            state.above >>= 1U;
            ++state.upTo;
        }
    }

} // namespace

GroundReceiveStreams::GroundReceiveStreams(std::span<GroundReceiveState> states)
    : m_states(states)
{
    std::ranges::fill(m_states, GroundReceiveState{});
}

GroundReceiveStreams::Accept GroundReceiveStreams::accept(NodeId source,
                                                          const GroundRecordView &record)
{
    GroundReceiveState *state = findOfType(source, record.messageId);
    if (state == nullptr)
    {
        const auto free =
            std::ranges::find_if(m_states, [](const GroundReceiveState &s) { return !s.used; });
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
        *state = GroundReceiveState{
            .used = true,
            .source = source,
            .senderStart = record.senderStart,
            .messageId = record.messageId,
            .upTo = record.oldestHeld > 0 ? record.oldestHeld - 1 : 0,
            .above = 0,
            .ackDue = false,
            .lastAck = std::nullopt,
        };
    }
    else if (record.oldestHeld > 0 && record.oldestHeld - 1 > state->upTo)
    {
        // The sender freed every record below oldestHeld: an ack of an older stream covered
        // them, and they never come again. The window moves up to it, never back.
        const std::uint32_t freed = record.oldestHeld - 1 - state->upTo;
        state->above = freed >= GROUND_WINDOW ? 0 : state->above >> freed;
        state->upTo = record.oldestHeld - 1;
        slide(*state);
    }

    if (record.number <= state->upTo)
    {
        return Accept::DUPLICATE;
    }
    const std::uint64_t ahead = std::uint64_t{record.number} - state->upTo - 1;
    if (ahead >= GROUND_WINDOW)
    {
        ++m_counters.droppedTooFar;
        return Accept::TOO_FAR;
    }
    return ((state->above >> ahead) & 1U) != 0 ? Accept::DUPLICATE : Accept::DELIVER;
}

void GroundReceiveStreams::markTaken(NodeId source,
                                     const GroundRecordView &record,
                                     time::TimePoint<time::SystemClock> /*now*/)
{
    GroundReceiveState *state = findOfRecord(source, record);
    if (state == nullptr || record.number <= state->upTo)
    {
        return;
    }
    const std::uint64_t ahead = std::uint64_t{record.number} - state->upTo - 1;
    if (ahead >= GROUND_WINDOW)
    {
        return;
    }
    state->above |= std::uint64_t{1} << ahead;
    slide(*state);
    state->ackDue = true;
}

void GroundReceiveStreams::markDuplicate(NodeId source,
                                         const GroundRecordView &record,
                                         time::TimePoint<time::SystemClock> /*now*/)
{
    GroundReceiveState *state = findOfRecord(source, record);
    if (state != nullptr)
    {
        state->ackDue = true;
    }
}

void GroundReceiveStreams::forget(NodeId source)
{
    for (GroundReceiveState &state : m_states)
    {
        if (state.used && state.source == source)
        {
            state = GroundReceiveState{};
        }
    }
}

GroundCounters GroundReceiveStreams::counters() const
{
    return m_counters;
}

GroundReceiveState *GroundReceiveStreams::findOfType(NodeId source, std::uint32_t messageId)
{
    const auto found =
        std::ranges::find_if(m_states, [source, messageId](const GroundReceiveState &s) {
            return s.used && s.source == source && s.messageId == messageId;
        });
    return found == m_states.end() ? nullptr : &*found;
}

GroundReceiveState *GroundReceiveStreams::findOfRecord(NodeId source,
                                                       const GroundRecordView &record)
{
    const auto found =
        std::ranges::find_if(m_states, [source, &record](const GroundReceiveState &s) {
            return s.used && s.source == source && s.messageId == record.messageId &&
                   s.senderStart == record.senderStart;
        });
    return found == m_states.end() ? nullptr : &*found;
}

} // namespace quadrille::datalink
