#include "datalink/services/node_layer.hpp"

#include "datalink.pb.h"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/envelope.hpp"
#include "datalink/models/node_entry.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/models/node_layer_counters.hpp"
#include "datalink/models/route.hpp"
#include "datalink/services/abs_node_layer_listener.hpp"
#include "datalink/services/link_layer.hpp"
#include "datalink/services/node_table.hpp"
#include "datalink/types/delivery.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/utilities/envelope_codec.hpp"
#include "time/types/clocks.hpp"

#include <pb.h>
#include <pb_decode.h>
#include <pb_encode.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

namespace
{
    using SysTime = time::TimePoint<time::SystemClock>;

    /** @brief Every type of node, to visit the whole table */
    constexpr std::array<NodeType, 3> EVERY_TYPE{
        NodeType::FLIGHT_CONTROLLER, NodeType::GATEWAY, NodeType::BACKEND};

    /**
     * @brief The destination written in an announcement, which no receiver reads: an
     *        announcement goes to each neighbour
     */
    constexpr NodeId ANNOUNCEMENT_DESTINATION = 0;

    static_assert(datalink_Announcement_size <= PAYLOAD_SIZE,
                  "an announcement must fit the payload of an envelope");

    /** @brief What an announcement says of its node */
    struct Announced
    {
        NodeType type{};
        std::uint32_t start{};
        std::optional<time::Duration> displayOffset;
    };

    /** @brief Decodes the payload of an announcement; nothing when it is not one */
    std::optional<Announced> decodeAnnouncement(const Envelope &envelope)
    {
        datalink_Announcement announcement = datalink_Announcement_init_zero;
        pb_istream_t stream = pb_istream_from_buffer(envelope.payload.data(), envelope.payloadSize);
        if (!pb_decode(&stream, datalink_Announcement_fields, &announcement) ||
            announcement.type < datalink_NodeType_FLIGHT_CONTROLLER ||
            announcement.type > datalink_NodeType_BACKEND)
        {
            return std::nullopt;
        }
        Announced announced;
        announced.type = static_cast<NodeType>(announcement.type);
        announced.start = announcement.start;
        if (announcement.display_offset_known)
        {
            announced.displayOffset = time::Duration{announcement.display_offset_us};
        }
        return announced;
    }

    /**
     * @brief Calls a function with each neighbour up of a link layer, which may call the layer
     * @note LinkLayer::forEachUp() forbids its callback to call the layer: each neighbour is
     *       found by a visit of its own, then given out of it. The neighbours are few.
     * @tparam TCallback A callable taking a Neighbour
     */
    template <class TCallback>
    void forEachUpCallingBack(const LinkLayer &link, TCallback callback)
    {
        for (std::size_t wanted = 0;; ++wanted)
        {
            std::optional<Neighbour> found;
            std::size_t index = 0;
            link.forEachUp([&found, &index, wanted](Neighbour neighbour) {
                if (index++ == wanted)
                {
                    found = neighbour;
                }
            });
            if (!found.has_value())
            {
                return;
            }
            callback(*found);
        }
    }

    /**
     * @brief Calls a function with the route of each node heard of a type, each route once
     * @tparam TCallback A callable taking a Route
     * @param skippedLink The routes on this link, if any, are left out
     */
    template <class TCallback>
    void forEachRouteTo(const NodeTable &table,
                        NodeType type,
                        std::optional<std::uint8_t> skippedLink,
                        TCallback callback)
    {
        table.forEachHeard(type, [&table, type, skippedLink, &callback](const NodeEntry &entry) {
            if (skippedLink == entry.route.link)
            {
                return;
            }
            // Given once: only for the first node heard of the type with that route.
            bool reached = false;
            bool givenBefore = false;
            table.forEachHeard(type, [&entry, &reached, &givenBefore](const NodeEntry &other) {
                if (&other == &entry)
                {
                    reached = true;
                }
                else if (!reached && other.route == entry.route)
                {
                    givenBefore = true;
                }
            });
            if (!givenBefore)
            {
                callback(entry.route);
            }
        });
    }
} // namespace

NodeLayer::NodeLayer(NodeIdentity self,
                     std::span<LinkLayer *const> links,
                     std::span<NodeEntry> nodes)
    : m_self(self),
      m_links(links),
      m_table(nodes)
{
}

void NodeLayer::start(AbsNodeLayerListener &listener)
{
    m_listener = &listener;
}

NodeLayer::SendResult NodeLayer::send(const Destination &destination,
                                      std::uint32_t messageId,
                                      Delivery delivery,
                                      std::span<const std::uint8_t> payload,
                                      SysTime now)
{
    if (payload.size() > PAYLOAD_SIZE)
    {
        return SendResult::TOO_LARGE;
    }
    if (destination.isNode())
    {
        const NodeEntry *entry = m_table.find(destination.node());
        if (entry == nullptr || entry->lost)
        {
            ++m_counters.noRoute;
            return entry == nullptr ? SendResult::UNKNOWN_NODE : SendResult::NO_ROUTE;
        }
    }
    else
    {
        bool heard = false;
        m_table.forEachHeard(destination.type(), [&heard](const NodeEntry &) { heard = true; });
        if (!heard)
        {
            ++m_counters.noNodeOfType;
            return SendResult::NO_NODE_OF_TYPE;
        }
    }

    m_outgoing.source = m_self.id;
    m_outgoing.destination = destination;
    m_outgoing.messageId = messageId;
    std::ranges::copy(payload, m_outgoing.payload.begin());
    m_outgoing.payloadSize = payload.size();
    const std::span<const std::uint8_t> envelope = encodeOutgoing();

    if (destination.isNode())
    {
        sendTo(m_table.find(destination.node())->route, delivery, envelope, now);
    }
    else
    {
        forEachRouteTo(m_table, destination.type(), std::nullopt, [&](Route route) {
            sendTo(route, delivery, envelope, now);
        });
    }
    return SendResult::OK;
}

bool NodeLayer::hasRoomTowards(NodeType type) const
{
    bool heard = false;
    bool room = true;
    forEachRouteTo(m_table, type, std::nullopt, [this, &heard, &room](Route route) {
        heard = true;
        room = room && routeHasRoom(route);
    });
    return heard && room;
}

bool NodeLayer::hasRoomTowards(NodeId node) const
{
    const NodeEntry *entry = m_table.find(node);
    return entry != nullptr && !entry->lost && routeHasRoom(entry->route);
}

bool NodeLayer::routeHasRoom(Route route) const
{
    const LinkLayer *link = linkOf(route.link);
    return link != nullptr && link->hasRoom(route.neighbour);
}

SysTime NodeLayer::process(SysTime now, std::optional<time::Duration> displayOffset)
{
    m_displayOffset = displayOffset;
    if (m_listener == nullptr)
    {
        return now + ANNOUNCE_PERIOD;
    }
    m_table.collectLost(now, [this](const NodeEntry &entry) {
        m_listener->onLost(entry.id, entry.type);
    });
    if (!m_nextAnnounce.has_value() || now >= *m_nextAnnounce)
    {
        m_nextAnnounce = now + ANNOUNCE_PERIOD;
        for (const LinkLayer *link : m_links)
        {
            forEachUpCallingBack(*link, [this, link, now](Neighbour neighbour) {
                announceTo(Route{.link = link->index(), .neighbour = neighbour}, now);
            });
        }
    }

    SysTime next = *m_nextAnnounce;
    for (const NodeType type : EVERY_TYPE)
    {
        m_table.forEachHeard(type, [&next](const NodeEntry &entry) {
            next = std::min(next, entry.lastHeard + LOST_AFTER);
        });
    }
    return next;
}

const NodeTable &NodeLayer::nodes() const
{
    return m_table;
}

NodeLayerCounters NodeLayer::counters() const
{
    return m_counters;
}

void NodeLayer::onEnvelope(std::uint8_t link,
                           Neighbour from,
                           Delivery delivery,
                           std::span<const std::uint8_t> envelope,
                           SysTime now)
{
    if (m_listener == nullptr)
    {
        return;
    }
    const std::optional<Envelope> decoded = codec::decodeEnvelope(envelope);
    if (!decoded.has_value())
    {
        ++m_counters.malformed;
        return;
    }
    // A message of this node come back to it, round a loop of links: nothing to learn from it.
    if (decoded->source == m_self.id)
    {
        return;
    }
    const Route route{.link = link, .neighbour = from};

    if (decoded->messageId == ANNOUNCEMENT_ID)
    {
        if (onAnnouncement(*decoded, route, now))
        {
            for (LinkLayer *other : m_links)
            {
                if (other->index() == link)
                {
                    continue;
                }
                forEachUpCallingBack(*other, [&](Neighbour neighbour) {
                    sendTo(Route{.link = other->index(), .neighbour = neighbour},
                           delivery,
                           envelope,
                           now);
                });
            }
        }
        return;
    }

    if (!m_table.onHeard(decoded->source, route, now))
    {
        ++m_counters.unknownSource;
        return;
    }
    const Destination &destination = decoded->destination;
    if (destination.isNode())
    {
        if (destination.node() == m_self.id)
        {
            m_listener->onMessage(decoded->source,
                                  decoded->messageId,
                                  std::span(decoded->payload).first(decoded->payloadSize),
                                  now);
            return;
        }
        relayToNode(destination.node(), link, delivery, envelope, now);
        return;
    }
    const bool forSelf = destination.type() == m_self.type;
    if (forSelf)
    {
        m_listener->onMessage(decoded->source,
                              decoded->messageId,
                              std::span(decoded->payload).first(decoded->payloadSize),
                              now);
    }
    relayToType(destination.type(), forSelf, link, delivery, envelope, now);
}

void NodeLayer::onNeighbourUp(std::uint8_t link, Neighbour neighbour, SysTime now)
{
    if (m_listener == nullptr)
    {
        return;
    }
    announceTo(Route{.link = link, .neighbour = neighbour}, now);
}

void NodeLayer::onNeighbourDown(std::uint8_t link, Neighbour neighbour)
{
    if (m_listener == nullptr)
    {
        return;
    }
    m_table.loseRoutedVia(
        Route{.link = link, .neighbour = neighbour},
        [this](const NodeEntry &entry) { m_listener->onLost(entry.id, entry.type); });
}

void NodeLayer::onIncompatible(std::uint8_t link, Neighbour neighbour, std::uint8_t version)
{
    if (m_listener == nullptr)
    {
        return;
    }
    m_listener->onIncompatible(link, neighbour, version);
}

bool NodeLayer::onAnnouncement(const Envelope &envelope, Route from, SysTime now)
{
    const std::optional<Announced> announced = decodeAnnouncement(envelope);
    if (!announced.has_value())
    {
        ++m_counters.malformed;
        return false;
    }
    const NodeTable::AnnounceOutcome outcome = m_table.onAnnouncement(envelope.source,
                                                                      announced->start,
                                                                      announced->type,
                                                                      announced->displayOffset,
                                                                      from,
                                                                      now);
    if (outcome.forgotten.has_value())
    {
        m_listener->onForgotten(*outcome.forgotten);
    }
    switch (outcome.kind)
    {
        case NodeTable::AnnounceOutcome::Kind::KNOWN:
            break;
        case NodeTable::AnnounceOutcome::Kind::APPEARED:
            m_listener->onAppeared(envelope.source, announced->type);
            break;
        case NodeTable::AnnounceOutcome::Kind::RESTARTED:
            // A node lost was told lost then.
            if (!outcome.wasLost)
            {
                m_listener->onLost(envelope.source, announced->type);
            }
            m_listener->onAppeared(envelope.source, announced->type);
            break;
        case NodeTable::AnnounceOutcome::Kind::IGNORED_FULL:
            ++m_counters.tableFull;
            m_listener->onTableFull(envelope.source);
            break;
    }
    return true;
}

void NodeLayer::relayToNode(NodeId destination,
                            std::uint8_t link,
                            Delivery delivery,
                            std::span<const std::uint8_t> envelope,
                            SysTime now)
{
    const NodeEntry *entry = m_table.find(destination);
    // Nothing goes back on the link it came from: with one link, nothing is relayed.
    if (entry == nullptr || entry->lost || entry->route.link == link)
    {
        ++m_counters.noRoute;
        return;
    }
    sendTo(entry->route, delivery, envelope, now);
}

void NodeLayer::relayToType(NodeType type,
                            bool forSelf,
                            std::uint8_t link,
                            Delivery delivery,
                            std::span<const std::uint8_t> envelope,
                            SysTime now)
{
    bool relayed = false;
    forEachRouteTo(m_table, type, link, [&](Route route) {
        relayed = true;
        sendTo(route, delivery, envelope, now);
    });
    if (!relayed && !forSelf)
    {
        ++m_counters.noNodeOfType;
    }
}

void NodeLayer::announceTo(Route route, SysTime now)
{
    datalink_Announcement announcement = datalink_Announcement_init_zero;
    announcement.type = static_cast<datalink_NodeType>(m_self.type);
    announcement.start = m_self.start;
    announcement.display_offset_known = m_displayOffset.has_value();
    announcement.display_offset_us = m_displayOffset.value_or(time::Duration{}).count();

    m_outgoing.source = m_self.id;
    m_outgoing.destination = Destination::ToNode(ANNOUNCEMENT_DESTINATION);
    m_outgoing.messageId = ANNOUNCEMENT_ID;
    pb_ostream_t stream =
        pb_ostream_from_buffer(m_outgoing.payload.data(), m_outgoing.payload.size());
    // An announcement always fits its payload: datalink_Announcement_size <= PAYLOAD_SIZE.
    static_cast<void>(pb_encode(&stream, datalink_Announcement_fields, &announcement));
    m_outgoing.payloadSize = stream.bytes_written;
    // Sent once: the next one comes after ANNOUNCE_PERIOD.
    sendTo(route, Delivery::NO_ACK, encodeOutgoing(), now);
}

std::span<const std::uint8_t> NodeLayer::encodeOutgoing()
{
    // Never 0: the payload is at most PAYLOAD_SIZE, and m_encoded holds the largest envelope.
    const std::size_t size = codec::encodeEnvelope(m_outgoing, m_encoded);
    return std::span(m_encoded).first(size);
}

void NodeLayer::sendTo(Route route,
                       Delivery delivery,
                       std::span<const std::uint8_t> envelope,
                       SysTime now)
{
    LinkLayer *link = linkOf(route.link);
    if (link == nullptr ||
        link->send(route.neighbour, delivery, envelope, now) != LinkLayer::SendResult::OK)
    {
        ++m_counters.linkRefused;
    }
}

LinkLayer *NodeLayer::linkOf(std::uint8_t index) const
{
    const auto found = std::ranges::find_if(m_links, [index](const LinkLayer *link) {
        return link->index() == index;
    });
    return found == m_links.end() ? nullptr : *found;
}

} // namespace quadrille::datalink
