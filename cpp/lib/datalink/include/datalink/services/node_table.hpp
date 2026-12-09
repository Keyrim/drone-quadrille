#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/node_entry.hpp"
#include "datalink/models/route.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief The nodes a node knows, in a fixed number of places given by the program
 * @note Pure logic: no thread, no lock, no allocation. The caller holds the lock of the node.
 */
class NodeTable
{
  public:
    /** @brief What an announcement changed */
    struct AnnounceOutcome
    {
        /** @brief The kind of change */
        enum class Kind : std::uint8_t
        {
            KNOWN,       ///< The node was known and not lost: only refreshed
            APPEARED,    ///< A new node, or a lost node heard again
            RESTARTED,   ///< A known node with another start number
            IGNORED_FULL ///< A new node, and no free place nor lost node to take
        };

        Kind kind{Kind::KNOWN};          ///< The kind of change
        std::optional<NodeId> forgotten; ///< The lost node whose place was taken
        bool wasLost{false};             ///< The node was lost before this announcement
    };

    /**
     * @brief Makes a table of the places it is given
     * @param entries The places; they are all freed
     */
    explicit NodeTable(std::span<NodeEntry> entries);

    /**
     * @brief Takes an announcement into account
     * @param id The identity of the announcing node
     * @param start Its start number
     * @param type Its program
     * @param displayOffset Its display offset, if it knows it
     * @param from The route the announcement came through
     * @param now The time on the system clock
     * @return What changed
     */
    AnnounceOutcome onAnnouncement(NodeId id,
                                   std::uint32_t start,
                                   NodeType type,
                                   std::optional<time::Duration> displayOffset,
                                   Route from,
                                   time::TimePoint<time::SystemClock> now);

    /**
     * @brief Takes a message heard from a node into account
     * @param id The identity of the sender
     * @param from The route the message came through
     * @param now The time on the system clock
     * @return True when the node is known and not lost; its route and its last time heard are
     *         then refreshed
     */
    [[nodiscard]] bool onHeard(NodeId id, Route from, time::TimePoint<time::SystemClock> now);

    /**
     * @brief Marks lost each node not heard for LOST_AFTER or more
     * @tparam TOnLost A callable taking a `const NodeEntry &`
     * @param now The time on the system clock
     * @param onLost Called once for each node that becomes lost
     */
    template <class TOnLost>
    void collectLost(time::TimePoint<time::SystemClock> now, TOnLost onLost)
    {
        for (NodeEntry &entry : m_entries)
        {
            if (entry.used && !entry.lost && now - entry.lastHeard >= LOST_AFTER)
            {
                entry.lost = true;
                onLost(static_cast<const NodeEntry &>(entry));
            }
        }
    }

    /**
     * @brief Marks lost each node whose route is the one given: its neighbour is down
     * @tparam TOnLost A callable taking a `const NodeEntry &`
     * @param route The route
     * @param onLost Called once for each node that becomes lost
     */
    template <class TOnLost>
    void loseRoutedVia(Route route, TOnLost onLost)
    {
        for (NodeEntry &entry : m_entries)
        {
            if (entry.used && !entry.lost && entry.route == route)
            {
                entry.lost = true;
                onLost(static_cast<const NodeEntry &>(entry));
            }
        }
    }

    /**
     * @brief Finds a node
     * @param id The identity of the node
     * @return The entry, lost or not; null when the node is unknown
     */
    [[nodiscard]] const NodeEntry *find(NodeId id) const;

    /**
     * @brief Visits the nodes of a type that are not lost
     * @tparam TCallback A callable taking a `const NodeEntry &`
     * @param type The type of the nodes
     * @param callback Called for each such node
     */
    template <class TCallback>
    void forEachHeard(NodeType type, TCallback callback) const
    {
        for (const NodeEntry &entry : m_entries)
        {
            if (entry.used && !entry.lost && entry.type == type)
            {
                callback(entry);
            }
        }
    }

    /**
     * @brief Visits the nodes of a type, lost or not
     * @tparam TCallback A callable taking a `const NodeEntry &`
     * @param type The type of the nodes
     * @param callback Called for each such node
     */
    template <class TCallback>
    void forEachOf(NodeType type, TCallback callback) const
    {
        for (const NodeEntry &entry : m_entries)
        {
            if (entry.used && entry.type == type)
            {
                callback(entry);
            }
        }
    }

  private:
    /** @brief The entry of a node, lost or not, or nullptr */
    NodeEntry *findMutable(NodeId id);

    std::span<NodeEntry> m_entries;
};

} // namespace quadrille::datalink
