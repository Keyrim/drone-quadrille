#include "datalink/services/node_table.hpp"
#include "datalink/models/node_entry.hpp"
#include "datalink/models/route.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <algorithm>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

NodeTable::NodeTable(std::span<NodeEntry> entries)
    : m_entries(entries)
{
    std::ranges::fill(m_entries, NodeEntry{});
}

NodeTable::AnnounceOutcome NodeTable::onAnnouncement(NodeId id,
                                                     std::uint32_t start,
                                                     NodeType type,
                                                     std::optional<time::Duration> displayOffset,
                                                     Route from,
                                                     time::TimePoint<time::SystemClock> now)
{
    AnnounceOutcome outcome;
    NodeEntry *entry = findMutable(id);

    if (entry != nullptr)
    {
        outcome.wasLost = entry->lost;
        if (entry->start != start)
        {
            outcome.kind = AnnounceOutcome::Kind::RESTARTED;
        }
        else if (entry->lost)
        {
            outcome.kind = AnnounceOutcome::Kind::APPEARED;
        }
    }
    else
    {
        outcome.kind = AnnounceOutcome::Kind::APPEARED;
        const auto free =
            std::ranges::find_if(m_entries, [](const NodeEntry &e) { return !e.used; });
        if (free != m_entries.end())
        {
            entry = &*free;
        }
        else
        {
            // Full: take the place of the lost node heard the longest ago
            for (NodeEntry &candidate : m_entries)
            {
                if (candidate.lost && (entry == nullptr || candidate.lastHeard < entry->lastHeard))
                {
                    entry = &candidate;
                }
            }
            if (entry == nullptr)
            {
                outcome.kind = AnnounceOutcome::Kind::IGNORED_FULL;
                return outcome;
            }
            outcome.forgotten = entry->id;
        }
    }

    entry->used = true;
    entry->lost = false;
    entry->id = id;
    entry->start = start;
    entry->type = type;
    entry->displayOffset = displayOffset;
    entry->route = from;
    entry->lastHeard = now;
    return outcome;
}

bool NodeTable::onHeard(NodeId id, Route from, time::TimePoint<time::SystemClock> now)
{
    NodeEntry *entry = findMutable(id);
    if (entry == nullptr || entry->lost)
    {
        return false;
    }
    entry->route = from;
    entry->lastHeard = now;
    return true;
}

const NodeEntry *NodeTable::find(NodeId id) const
{
    const auto found =
        std::ranges::find_if(m_entries, [id](const NodeEntry &e) { return e.used && e.id == id; });
    return found == m_entries.end() ? nullptr : &*found;
}

NodeEntry *NodeTable::findMutable(NodeId id)
{
    const auto found =
        std::ranges::find_if(m_entries, [id](const NodeEntry &e) { return e.used && e.id == id; });
    return found == m_entries.end() ? nullptr : &*found;
}

} // namespace quadrille::datalink
