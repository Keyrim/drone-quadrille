#pragma once

#include "datalink/models/destination.hpp"
#include "datalink/models/envelope.hpp"
#include "datalink/models/node_entry.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/models/node_layer_counters.hpp"
#include "datalink/models/route.hpp"
#include "datalink/services/abs_link_layer_listener.hpp"
#include "datalink/services/abs_node_layer_listener.hpp"
#include "datalink/services/link_layer.hpp"
#include "datalink/services/node_table.hpp"
#include "datalink/types/delivery.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief The node layer of a node: knows the other nodes by their announcements, sends a message
 *        to the route of its destination, and relays between its links
 *
 * The node announces itself, its type, its start number and its display offset, to each neighbour
 * up of each link every ANNOUNCE_PERIOD, and at once to a neighbour that comes up. An
 * announcement makes its node appear in the table, with the route it came through. A node is lost
 * when nothing comes from it for LOST_AFTER, and at once when the neighbour of its route goes
 * down; it is lost then appeared when it announces another start number.
 *
 * A message to a node goes to the neighbour of its route; a message to a type, to the neighbour
 * of the route of each node heard of that type, each neighbour once. A message from a node not
 * heard is dropped. A message for this node, or for its type, goes to the listener. The relay: a
 * message for another node goes to the route of its destination, and a message for a type to the
 * routes of the nodes of that type, with the delivery it came with; an announcement goes to each
 * neighbour up of the other links. Nothing goes back on the link it came from: with one link,
 * nothing is relayed. What is dropped is counted.
 *
 * Passive: it reads no clock and starts no thread; the time is given to each call. Not
 * reentrant: its link layers call it, and are called by it, as LinkLayer says; its listener may
 * call send() and hasRoomTowards(). It allocates nothing: its places are given by the program.
 */
class NodeLayer final : public AbsLinkLayerListener
{
  public:
    /** @brief Why send() did not send a message */
    enum class SendResult : std::uint8_t
    {
        OK,              ///< Given to the link layer of each route; a block it refuses is counted
        UNKNOWN_NODE,    ///< The destination node is not in the table: dropped
        NO_NODE_OF_TYPE, ///< No node of the destination type is heard: dropped
        NO_ROUTE,        ///< The destination node is lost: dropped
        TOO_LARGE        ///< The payload is longer than PAYLOAD_SIZE: dropped
    };

    /**
     * @brief Makes a node layer over the link layers of the node, with no node known
     * @param self The node itself, as it announces itself
     * @param links The link layers of the node, each with a different index; the node layer
     *        listens to them once started
     * @param nodes The places of the table of the nodes, emptied here
     */
    NodeLayer(NodeIdentity self, std::span<LinkLayer *const> links, std::span<NodeEntry> nodes);

    /**
     * @brief Starts: the messages and the nodes are told from now on
     * @note The link layers are started after it, with this layer as their listener.
     * @param listener Told the messages and the nodes, from the calls of this layer
     */
    void start(AbsNodeLayerListener &listener);

    /**
     * @brief Sends a message to a node, or to every node of a type, through their routes
     * @param destination The node, or the type
     * @param messageId The id of the message
     * @param delivery How each link carries it
     * @param payload The encoded message, at most PAYLOAD_SIZE bytes
     * @param now The time
     * @return OK when given to the link layer of each route, else why it is dropped; UNKNOWN_NODE
     *         and NO_ROUTE are counted in noRoute, NO_NODE_OF_TYPE in noNodeOfType. A block that
     *         a link layer refuses is counted in linkRefused; hasRoomTowards() says beforehand
     *         whether it would be.
     */
    [[nodiscard]] SendResult send(const Destination &destination,
                                  std::uint32_t messageId,
                                  Delivery delivery,
                                  std::span<const std::uint8_t> payload,
                                  time::TimePoint<time::SystemClock> now);

    /**
     * @brief Tell whether a message to a type would be taken by the link layers now, ACKED
     * @param type The type
     * @return True when a node of the type is heard, and the link layer of each route to the
     *         nodes of the type has room towards its neighbour
     */
    [[nodiscard]] bool hasRoomTowards(NodeType type) const;

    /**
     * @brief Tell whether a message to a node would be taken by the link layer now, ACKED
     * @param node The node
     * @return True when the node is in the table, is not lost, and the link layer of its route
     *         has room towards the neighbour of the route
     */
    [[nodiscard]] bool hasRoomTowards(NodeId node) const;

    /**
     * @brief Does what is due: the announcements, the nodes lost
     * @param now The time
     * @param displayOffset The display offset of this node, if known, put in its announcements
     * @return The next time something is due: the next announcement, or a node to lose
     */
    [[nodiscard]] time::TimePoint<time::SystemClock> process(
        time::TimePoint<time::SystemClock> now, std::optional<time::Duration> displayOffset);

    /**
     * @brief Get the table of the nodes
     * @return The table
     */
    [[nodiscard]] const NodeTable &nodes() const;

    /**
     * @brief Get what the layer dropped
     * @return The counts since it was made
     */
    [[nodiscard]] NodeLayerCounters counters() const;

    /**
     * @brief Takes an envelope: an announcement, a message for this node, or one to relay
     * @note The relay sends the envelope as it came, with the delivery it came with.
     */
    void onEnvelope(std::uint8_t link,
                    Neighbour from,
                    Delivery delivery,
                    std::span<const std::uint8_t> envelope,
                    time::TimePoint<time::SystemClock> now) override;

    /** @brief Announces this node to the neighbour, at once */
    void onNeighbourUp(std::uint8_t link,
                       Neighbour neighbour,
                       time::TimePoint<time::SystemClock> now) override;

    /** @brief Loses the nodes whose route is the neighbour, at once */
    void onNeighbourDown(std::uint8_t link, Neighbour neighbour) override;

    /** @brief Tells the listener */
    void onIncompatible(std::uint8_t link, Neighbour neighbour, std::uint8_t version) override;

  private:
    /**
     * @brief Takes an announcement into the table, and tells the listener what changed
     * @return False when its payload does not decode, counted in malformed: not relayed
     */
    [[nodiscard]] bool onAnnouncement(const Envelope &envelope,
                                      Route from,
                                      time::TimePoint<time::SystemClock> now);
    /** @brief Relays a message for another node to the route of its destination */
    void relayToNode(NodeId destination,
                     std::uint8_t link,
                     Delivery delivery,
                     std::span<const std::uint8_t> envelope,
                     time::TimePoint<time::SystemClock> now);
    /**
     * @brief Relays a message for a type to the routes of its nodes on the other links
     * @param forSelf The type is the type of this node: a type with no other node is not counted
     */
    void relayToType(NodeType type,
                     bool forSelf,
                     std::uint8_t link,
                     Delivery delivery,
                     std::span<const std::uint8_t> envelope,
                     time::TimePoint<time::SystemClock> now);
    /** @brief Sends the announcement of this node to a neighbour, NO_ACK */
    void announceTo(Route route, time::TimePoint<time::SystemClock> now);
    /** @brief Encodes m_outgoing in m_encoded, and gives the bytes */
    [[nodiscard]] std::span<const std::uint8_t> encodeOutgoing();
    /** @brief Gives an envelope to the link layer of a route; a refusal is counted */
    void sendTo(Route route,
                Delivery delivery,
                std::span<const std::uint8_t> envelope,
                time::TimePoint<time::SystemClock> now);
    /** @brief Tells whether the link layer of a route has room towards its neighbour */
    [[nodiscard]] bool routeHasRoom(Route route) const;
    /** @brief The link layer of an index, or nullptr */
    [[nodiscard]] LinkLayer *linkOf(std::uint8_t index) const;

    NodeIdentity m_self;
    std::span<LinkLayer *const> m_links;
    NodeTable m_table;
    AbsNodeLayerListener *m_listener{nullptr};
    std::optional<time::TimePoint<time::SystemClock>> m_nextAnnounce; ///< None: due at once
    std::optional<time::Duration> m_displayOffset; ///< As last given to process()
    NodeLayerCounters m_counters{};
    Envelope m_outgoing{};                                              ///< The envelope being sent
    std::array<std::uint8_t, LinkLayer::MAX_ENVELOPE_SIZE> m_encoded{}; ///< Its bytes
};

} // namespace quadrille::datalink
