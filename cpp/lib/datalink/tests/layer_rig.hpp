#pragma once

#include "block_inbox.hpp"
#include "memory_link.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/in_flight_frame.hpp"
#include "datalink/models/link_layer_storage.hpp"
#include "datalink/models/link_timing.hpp"
#include "datalink/models/neighbour_entry.hpp"
#include "datalink/models/node_entry.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_node_layer_listener.hpp"
#include "datalink/services/link_layer.hpp"
#include "datalink/services/node_layer.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"

#include <act_os/clock.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iterator>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace quadrille::datalink
{

/**
 * @brief Nodes made of link layers and a node layer, joined by MemoryLink, for the tests
 *
 * The test adds the nodes, joins them by connect() or join(), then calls start(). Each link
 * queues the blocks it receives in a BlockInbox; pump() gives them to their link layer, in turn,
 * until none is left: a layer is so never called from inside its own calls. The time is manual:
 * advance() steps it by TICK_PERIOD, and at each step runs process() of every layer, then pumps,
 * as the thread of datalink does. What each node layer tells is kept by the Listener of its node.
 * @note Allocates: on the laptop only.
 */
class LayerRig
{
  public:
    using SysTime = act::os::Clock::time_point;

    /** @brief The time the rig starts at: any time, far from 0 */
    static constexpr SysTime T0{std::chrono::seconds(100)};
    /** @brief The neighbours each link layer knows at most */
    static constexpr std::size_t NEIGHBOURS = 4;
    /** @brief The DATA in flight on each link layer at most */
    static constexpr std::size_t IN_FLIGHT = NEIGHBOURS * MAX_IN_FLIGHT_PER_NEIGHBOUR;
    /** @brief The places of the table of the nodes of a node, unless made with fewer */
    static constexpr std::size_t NODES = 8;
    /** @brief The most blocks pump() gives before it reports a loop */
    static constexpr std::size_t PUMP_LIMIT = 10000;

    /** @brief What a node layer told its listener */
    struct Event
    {
        /** @brief Which call */
        enum class Kind : std::uint8_t
        {
            MESSAGE,     ///< onMessage()
            APPEARED,    ///< onAppeared()
            LOST,        ///< onLost()
            FORGOTTEN,   ///< onForgotten()
            TABLE_FULL,  ///< onTableFull()
            INCOMPATIBLE ///< onIncompatible()
        };

        Kind kind{};                       ///< Which call
        NodeId node{};                     ///< The node, the source of a message
        NodeType type{};                   ///< APPEARED, LOST: its program
        std::uint32_t messageId{};         ///< MESSAGE: its id
        std::vector<std::uint8_t> payload; ///< MESSAGE: its payload
        std::uint8_t link{};               ///< INCOMPATIBLE: the index of the link layer
        Neighbour neighbour{};             ///< INCOMPATIBLE: the neighbour
        std::uint8_t version{};            ///< INCOMPATIBLE: its version
        SysTime time;                      ///< The time of the rig when it was told
    };

    /** @brief The listener of a node layer: keeps every call, in order, with the time of the rig */
    class Listener final : public AbsNodeLayerListener
    {
      public:
        /**
         * @brief Constructor
         * @param clock The time of the rig, read at each call
         */
        explicit Listener(const SysTime &clock)
            : m_clock(clock)
        {
        }

        ~Listener() = default;
        Listener(const Listener &) = delete;
        Listener(Listener &&) = delete;
        Listener &operator=(const Listener &) = delete;
        Listener &operator=(Listener &&) = delete;

        void onMessage(NodeId source,
                       std::uint32_t messageId,
                       std::span<const std::uint8_t> payload,
                       SysTime now) override
        {
            Event &event = record(Event::Kind::MESSAGE, source);
            event.messageId = messageId;
            event.payload.assign(payload.begin(), payload.end());
            event.time = now;
        }

        void onAppeared(NodeId node, NodeType type) override
        {
            record(Event::Kind::APPEARED, node).type = type;
        }

        void onLost(NodeId node, NodeType type) override
        {
            record(Event::Kind::LOST, node).type = type;
        }

        void onForgotten(NodeId node) override
        {
            record(Event::Kind::FORGOTTEN, node);
        }

        void onTableFull(NodeId ignored) override
        {
            record(Event::Kind::TABLE_FULL, ignored);
        }

        void onIncompatible(std::uint8_t link, Neighbour neighbour, std::uint8_t version) override
        {
            Event &event = record(Event::Kind::INCOMPATIBLE, 0);
            event.link = link;
            event.neighbour = neighbour;
            event.version = version;
        }

        /**
         * @brief Get every call kept, in order
         * @return The calls since the listener was made or cleared
         */
        [[nodiscard]] const std::vector<Event> &events() const
        {
            return m_events;
        }

        /**
         * @brief Get the calls of a kind about a node, in order
         * @param kind The kind
         * @param node The node
         * @return The calls since the listener was made or cleared
         */
        [[nodiscard]] std::vector<Event> about(Event::Kind kind, NodeId node) const
        {
            std::vector<Event> found;
            std::ranges::copy_if(m_events,
                                 std::back_inserter(found),
                                 [kind, node](const Event &event) {
                                     return event.kind == kind && event.node == node;
                                 });
            return found;
        }

        /**
         * @brief Get the kinds of the calls about a node, in order
         * @param node The node
         * @return One kind per call
         */
        [[nodiscard]] std::vector<Event::Kind> kindsAbout(NodeId node) const
        {
            std::vector<Event::Kind> kinds;
            for (const Event &event : m_events)
            {
                if (event.node == node)
                {
                    kinds.push_back(event.kind);
                }
            }
            return kinds;
        }

        /** @brief Forgets the calls kept */
        void clear()
        {
            m_events.clear();
        }

      private:
        /** @brief Keeps a new call, and gives it to be completed */
        Event &record(Event::Kind kind, NodeId node)
        {
            Event &event = m_events.emplace_back();
            event.kind = kind;
            event.node = node;
            event.time = m_clock;
            return event;
        }

        const SysTime &m_clock;
        std::vector<Event> m_events;
    };

    /** @brief One link of a node: its MemoryLink, its inbox, its link layer and its places */
    struct Link
    {
        /**
         * @brief Makes the link, listened to by its inbox
         * @param address The address of this end
         */
        explicit Link(Neighbour address)
            : address(address),
              memory(address)
        {
            EXPECT_EQ(memory.start(inbox), AbsLink::StartResult::OK);
        }

        /**
         * @brief Get the link layer
         * @return The layer, as last made
         */
        LinkLayer &layer()
        {
            if (!made.has_value())
            {
                std::abort(); // used before LayerRig::start(): a bug of the test
            }
            return *made;
        }

        Neighbour address;                                   ///< The address of this end
        MemoryLink memory;                                   ///< The link
        BlockInbox inbox;                                    ///< The blocks it received
        std::array<NeighbourEntry, NEIGHBOURS> neighbours{}; ///< The neighbour table
        std::array<InFlightFrame, IN_FLIGHT> inFlight{};     ///< The window
        std::optional<LinkLayer> made;                       ///< The link layer, through layer()
        std::vector<std::vector<std::uint8_t>> received;     ///< Each block given to the layer
    };

    /** @brief One node: its links, its node layer, its table and its listener */
    struct Node
    {
        /**
         * @brief Makes a node with no link
         * @param identity Its identity
         * @param nodes The places of its table, at most NODES
         * @param clock The time of the rig
         */
        Node(NodeIdentity identity, std::size_t nodes, const SysTime &clock)
            : identity(identity),
              tableSize(nodes),
              listener(clock)
        {
        }

        /**
         * @brief Get the node layer
         * @return The layer, as last made
         */
        NodeLayer &layer()
        {
            if (!made.has_value())
            {
                std::abort(); // used before LayerRig::start(): a bug of the test
            }
            return *made;
        }

        /**
         * @brief Get a link
         * @param index Its index, in the order the links were added
         * @return The link
         */
        Link &link(std::size_t index)
        {
            return *links.at(index);
        }

        NodeIdentity identity;                    ///< As it announces itself
        std::size_t tableSize;                    ///< The places of its table in use
        std::vector<std::unique_ptr<Link>> links; ///< Its links, index i at i
        std::vector<LinkLayer *> layers;          ///< Its link layers, for its node layer
        std::array<NodeEntry, NODES> entries{};   ///< Its table
        std::optional<NodeLayer> made;            ///< Its node layer, through layer()
        Listener listener;                        ///< What its node layer told
        std::optional<act::os::Clock::duration> displayOffset; ///< Given to its process()
    };

    /**
     * @brief Makes a rig with no node, at T0
     * @param timing The times of every link layer
     */
    explicit LayerRig(LinkTiming timing = UDP_TIMING)
        : m_timing(timing)
    {
    }

    ~LayerRig() = default;
    LayerRig(const LayerRig &) = delete;
    LayerRig(LayerRig &&) = delete;
    LayerRig &operator=(const LayerRig &) = delete;
    LayerRig &operator=(LayerRig &&) = delete;

    /**
     * @brief Adds a node with no link; its start number is its rank among the nodes, from 1, so
     *        that each node meets the others with a start of its own
     * @param id Its identity
     * @param type Its program
     * @param nodes The places of its table, at most NODES
     * @return The node
     */
    Node &addNode(NodeId id, NodeType type, std::size_t nodes = NODES)
    {
        const auto start = static_cast<std::uint32_t>(m_nodes.size() + 1);
        return *m_nodes.emplace_back(
            std::make_unique<Node>(NodeIdentity{.id = id, .type = type, .start = start},
                                   nodes,
                                   m_now));
    }

    /**
     * @brief Joins two nodes by a new link on each, as a drone and the ground
     * @param from The first node
     * @param to The second node
     */
    void connect(Node &from, Node &to)
    {
        Link &second = addLink(to);
        Link &first = addLink(from);
        MemoryLink::Connect(first.memory, second.memory);
    }

    /**
     * @brief Joins a node by a new link to a link of another, shared with the nodes on it
     * @param from The node joined
     * @param to The node whose link is shared
     * @param link The index of the link shared
     */
    void join(Node &from, Node &to, std::size_t link)
    {
        Link &shared = to.link(link);
        Link &joined = addLink(from);
        MemoryLink::Join(shared.memory, joined.memory);
    }

    /** @brief Makes the layers of every node, starts them, then pumps: the handshakes are done */
    void start()
    {
        for (const std::unique_ptr<Node> &node : m_nodes)
        {
            make(*node);
        }
        for (const std::unique_ptr<Node> &node : m_nodes)
        {
            startLayers(*node);
        }
        pump();
    }

    /**
     * @brief Makes the layers of a node again, as a program that starts again, and starts them
     * @param node The node
     * @param start Its new start number
     */
    void restart(Node &node, std::uint32_t start)
    {
        node.identity.start = start;
        node.listener.clear();
        for (const std::unique_ptr<Link> &link : node.links)
        {
            link->inbox.clear();
        }
        make(node);
        startLayers(node);
        pump();
    }

    /**
     * @brief Runs the time: at each TICK_PERIOD, process() of every layer, then pump()
     * @param duration How long, rounded down to a multiple of TICK_PERIOD
     */
    void advance(act::os::Clock::duration duration)
    {
        for (act::os::Clock::duration elapsed = TICK_PERIOD; elapsed <= duration;
             elapsed += TICK_PERIOD)
        {
            m_now += TICK_PERIOD;
            for (const std::unique_ptr<Node> &node : m_nodes)
            {
                for (const std::unique_ptr<Link> &link : node->links)
                {
                    static_cast<void>(link->layer().process(m_now));
                }
                static_cast<void>(node->layer().process(m_now, node->displayOffset));
            }
            pump();
        }
    }

    /** @brief Gives the blocks queued to their link layers, in turn, until none is left */
    void pump()
    {
        for (std::size_t given = 0; given < PUMP_LIMIT; ++given)
        {
            bool any = false;
            for (const std::unique_ptr<Node> &node : m_nodes)
            {
                for (const std::unique_ptr<Link> &link : node->links)
                {
                    any = deliverOne(*link) || any;
                }
            }
            if (!any)
            {
                return;
            }
        }
        ADD_FAILURE() << "pump: the layers never stop sending to each other";
    }

    /**
     * @brief Get the time of the rig
     * @return T0, plus what advance() ran
     */
    [[nodiscard]] SysTime now() const
    {
        return m_now;
    }

  private:
    /** @brief Adds a link to a node, with an address of its own */
    Link &addLink(Node &node)
    {
        constexpr Neighbour LINKS_PER_NODE = 16;
        const auto nodeIndex =
            static_cast<Neighbour>(std::ranges::find_if(m_nodes,
                                                        [&node](const std::unique_ptr<Node> &made) {
                                                            return made.get() == &node;
                                                        }) -
                                   m_nodes.begin());
        const Neighbour address = ((nodeIndex + 1) * LINKS_PER_NODE) + node.links.size();
        return *node.links.emplace_back(std::make_unique<Link>(address));
    }

    /** @brief Makes the link layers and the node layer of a node, not started */
    void make(Node &node)
    {
        node.layers.clear();
        for (std::size_t index = 0; index < node.links.size(); ++index)
        {
            Link &link = *node.links[index];
            link.made.emplace(
                static_cast<std::uint8_t>(index),
                link.memory,
                m_timing,
                MAX_IN_FLIGHT_PER_NEIGHBOUR,
                node.identity.start,
                LinkLayerStorage{.neighbours = link.neighbours, .inFlight = link.inFlight});
            node.layers.push_back(&*link.made);
        }
        node.made.emplace(node.identity,
                          std::span<LinkLayer *const>(node.layers),
                          std::span(node.entries).first(node.tableSize));
    }

    /** @brief Starts the node layer of a node, then its link layers */
    void startLayers(Node &node)
    {
        node.layer().start(node.listener);
        for (const std::unique_ptr<Link> &link : node.links)
        {
            link->layer().start(node.layer(), m_now);
        }
    }

    /** @brief Gives the oldest block queued for a link to its layer, and keeps it */
    bool deliverOne(Link &link)
    {
        return link.inbox.deliverOne(
            [this, &link](Neighbour from, std::span<const std::uint8_t> block) {
                link.received.emplace_back(block.begin(), block.end());
                link.layer().onBlock(from, block, m_now);
            });
    }

    LinkTiming m_timing;
    SysTime m_now{T0};
    std::vector<std::unique_ptr<Node>> m_nodes;
};

} // namespace quadrille::datalink
