#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/datalink_storage.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/envelope.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/models/reliable_record_view.hpp"
#include "datalink/models/service_link.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_datalink_driver_listener.hpp"
#include "datalink/services/abs_datalink_service_port.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/services/abs_node_layer_listener.hpp"
#include "datalink/services/frame_queue.hpp"
#include "datalink/services/ground_sender_base.hpp"
#include "datalink/services/ground_watch.hpp"
#include "datalink/services/link_layer.hpp"
#include "datalink/services/message_delivery.hpp"
#include "datalink/services/message_watch.hpp"
#include "datalink/services/node_layer.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/services/reliable_receive_streams.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/services/service_list.hpp"
#include "datalink/types/delivery.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/types/take_result.hpp"
#include "diag/services/logger.hpp"
#include "time/services/timer.hpp"
#include "time/types/clocks.hpp"

#include <act_foundation/services/abs_manager.hpp>
#include <pb.h>
#include <pb_decode.h>
#include <pb_encode.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <type_traits>

namespace quadrille::time
{
class TimeManager;
} // namespace quadrille::time

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::datalink
{

class AbsDatalinkDriver;

/**
 * @brief The messages between the nodes, over the links of this node: the link layer of each
 *        link, the node layer above them, the services and the reliable delivery on top, and the
 *        watches of the components (docs/architecture/components/datalink.md)
 *
 * One thread does all the work, the one of the driver, and is the only caller of the layers. At
 * each turn it tells the new node watches of the nodes heard, gives each block received to the
 * link layer of its link, gives each message sent to the node layer, runs each GroundSender into
 * the room towards the backend, then process() of each service, and on a backend the
 * acknowledgements of the records received; then it runs process() of every layer. A Timer of the
 * system clock wakes it every TICK_PERIOD; a block received, a message sent, a record kept or a
 * call of runLocked() wake it at once. The methods of the watches and of the services are called
 * in it.
 *
 * The services (AbsDatalinkService) are offered the messages of the ids reserved to datalink,
 * other than the announcement, in the order they were linked, until one takes it; they are told
 * of the nodes after the node watches. The manager serves them as their AbsDatalinkServicePort.
 *
 * @note The lock of the driver guards what the other threads share with the thread: the queues,
 *       the lists of the watches, of the senders and of the services, the records kept, and the
 *       layers. The thread holds it while it runs the layers and the services, and releases it
 *       around each call out of datalink: a block given to a link, a log, a watch,
 *       AbsDatalinkServicePort::callUnlocked(). So a watch may use the manager, and a log may come
 *       back into a GroundSender through a sink that sends to the ground.
 */
class DatalinkManager : public act::foundation::AbsManager,
                        public AbsDatalinkDriverListener,
                        public AbsDatalinkServicePort,
                        private AbsNodeLayerListener
{
  public:
    /** @brief Why send() failed */
    enum class SendResult : std::uint8_t
    {
        OK,          ///< The message is copied, and given to the node layer by the thread
        QUEUE_FULL,  ///< OUTGOING_FRAMES messages wait for the thread already: dropped
        TOO_LARGE,   ///< The message is larger than PAYLOAD_SIZE once encoded: dropped
        UNKNOWN_NODE ///< The destination is a node the table does not hold: dropped
    };

    /** @brief Why linkService() did not link a service */
    enum class LinkServiceResult : std::uint8_t
    {
        OK,     ///< Linked, after the services linked before it
        CLAIMED ///< A service of the same claim is linked: logged as an error, never called
    };

  public:
    /**
     * @brief Constructor; nothing runs until init()
     * @param time The time, whose system clock times datalink; must outlive the manager
     * @param diag The logs, which gives the logger `datalink`; must outlive the manager
     * @param driver The thread and the lock of the node; must outlive the manager
     * @param links The links of the node, 1 to MAX_LINKS, in the order of storage.links; read
     *              here only. A link must outlive the manager; its timing is consistent.
     * @param self What this node is to the others
     * @param storage The memory of the manager, with the places of each link layer of links;
     *                must outlive it
     */
    DatalinkManager(time::TimeManager &time,
                    diag::DiagManager &diag,
                    AbsDatalinkDriver &driver,
                    std::span<const LinkConfig> links,
                    NodeIdentity self,
                    DatalinkStorage storage);

    /** @brief Stop, so that nothing calls the manager once it is gone */
    ~DatalinkManager() override;

    DatalinkManager(const DatalinkManager &) = delete;
    DatalinkManager(DatalinkManager &&) = delete;
    DatalinkManager &operator=(const DatalinkManager &) = delete;
    DatalinkManager &operator=(DatalinkManager &&) = delete;

  public:
    /**
     * @brief Start the thread, the links and the tick; the first turn of the thread starts the
     *        layers, which greet the fixed neighbours and announce the node
     * @return true if all started, false otherwise, the reason logged: the links or their
     *         storage given to the constructor are not valid, or a link or the thread did not
     *         start
     */
    bool init() override;

    /**
     * @brief Stop the tick, the thread, then the links; nothing when not started
     * @note A link may still give a block between the stop of the thread and its own: it is
     *       queued, and taken by no thread.
     * @note Never called from the thread of datalink, so never from a watch.
     */
    void stop();

    /**
     * @brief Send a message to one node, or to every node of a type, ACKED or NO_ACK as its
     *        MessageDelivery says
     * @note Copies the message and returns at once: the thread of datalink gives it to the node
     *       layer. Callable from any thread, never from an interrupt. What happens on the links is
     *       counted, not returned: a message to a type with no node heard, or that a hop drops,
     *       is lost.
     * @note OK does not mean that the first hop took it. An ACKED message whose first hop has its
     *       window full, as is normal while the reliable delivery drains a backlog, is refused by
     *       the link layer, counted in NodeLayerCounters::linkRefused and
     *       LinkLayerCounters::refusedWindowFull, and dropped. What must reach the backend goes
     *       through a GroundSender.
     * @note Logs nothing, the failure being returned: a log would come back into it through a
     *       sink that sends to the ground.
     * @tparam TMessage The structure nanopb makes of the message, with a msgid of a component
     * @param destination Where the message goes
     * @param message The message
     * @return OK, or why the message is not sent
     */
    template <class TMessage>
    [[nodiscard]] SendResult send(const Destination &destination, const TMessage &message)
    {
        using Descriptor = nanopb::MessageDescriptor<TMessage>;
        static_assert(Descriptor::has_msgid(), "the message has no msgid option");
        static_assert(Descriptor::msgid() >= FIRST_COMPONENT_MESSAGE_ID,
                      "the ids below FIRST_COMPONENT_MESSAGE_ID belong to datalink");

        Envelope envelope{};
        pb_ostream_t stream =
            pb_ostream_from_buffer(envelope.payload.data(), envelope.payload.size());
        if (!pb_encode(&stream, Descriptor::fields(), &message))
        {
            return SendResult::TOO_LARGE;
        }
        envelope.source = m_self.id;
        envelope.destination = destination;
        envelope.messageId = Descriptor::msgid();
        envelope.payloadSize = stream.bytes_written;
        return queueMessage(envelope, MessageDelivery<TMessage>::DELIVERY);
    }

    /**
     * @brief Make the watch of a message type, bound to a method of its owner
     * @note At start-up, once the manager is started: the watch is a member of its owner, made
     *       with it. A type already watched is logged as an error, and the new watch is never
     *       called.
     * @tparam TMessage The structure nanopb makes of the message, with a msgid of a component
     * @tparam Method `void (Owner::*)(NodeId source, const TMessage &message)`: called in the
     *                thread of datalink for each message of the type; a payload that does not
     *                decode is counted in NodeLayerCounters::malformed, not logged
     * @param owner The object whose method is called; must outlive the watch
     * @return The watch, linked
     */
    template <class TMessage, auto Method>
    [[nodiscard]] MessageWatch watchMessages(auto &owner)
    {
        using Descriptor = nanopb::MessageDescriptor<TMessage>;
        using Owner = std::remove_reference_t<decltype(owner)>;
        static_assert(Descriptor::has_msgid(), "the message has no msgid option");
        static_assert(Descriptor::msgid() >= FIRST_COMPONENT_MESSAGE_ID,
                      "the ids below FIRST_COMPONENT_MESSAGE_ID belong to datalink");

        const MessageWatch::Deliver deliver =
            [](void *target, NodeId source, std::span<const std::uint8_t> payload) {
                TMessage message{};
                pb_istream_t stream = pb_istream_from_buffer(payload.data(), payload.size());
                if (!pb_decode(&stream, Descriptor::fields(), &message))
                {
                    return MessageWatch::DeliverResult::MALFORMED;
                }
                (static_cast<Owner *>(target)->*Method)(source, message);
                return MessageWatch::DeliverResult::OK;
            };
        return MessageWatch{*this, Descriptor::msgid(), &owner, deliver};
    }

    /**
     * @brief Make the watch of the nodes of a type, bound to two methods of its owner
     * @note At start-up, once the manager is started: the watch is a member of its owner, made
     *       with it. It is told, in the thread of datalink, of each node of the type already
     *       heard, as if it had just appeared.
     * @tparam OnAppeared `void (Owner::*)(NodeId node)`: called when a node of the type appears,
     *                    in the thread of datalink
     * @tparam OnLost `void (Owner::*)(NodeId node)`: called when a node of the type is lost, in
     *                the thread of datalink; a node that restarts is lost then appears
     * @param owner The object whose methods are called; must outlive the watch
     * @param type The type of the nodes watched
     * @return The watch, linked
     */
    template <auto OnAppeared, auto OnLost>
    [[nodiscard]] NodeWatch watchNodes(auto &owner, NodeType type)
    {
        using Owner = std::remove_reference_t<decltype(owner)>;
        const NodeWatch::Notify onAppeared = [](void *target, NodeId node) {
            (static_cast<Owner *>(target)->*OnAppeared)(node);
        };
        const NodeWatch::Notify onLost = [](void *target, NodeId node) {
            (static_cast<Owner *>(target)->*OnLost)(node);
        };
        return NodeWatch{*this, type, &owner, onAppeared, onLost};
    }

    /**
     * @brief Make the watch of the records of the reliable delivery of a message type, on a
     *        backend, bound to a method of its owner
     * @note At start-up, once the manager is started: the watch is a member of its owner, made
     *       with it. A type already watched is logged as an error, and the new watch is never
     *       called.
     * @tparam TMessage The structure nanopb makes of the message, with a msgid of a component
     * @tparam Method `TakeResult (Owner::*)(NodeId source, const TMessage &message)`: called in
     *                the thread of datalink once for each record of the type, in the order they
     *                come; the record is acknowledged once it answers OK. A payload that does
     *                not decode is counted in NodeLayerCounters::malformed, not logged, and
     *                acknowledged.
     * @param owner The object whose method is called; must outlive the watch
     * @return The watch, linked
     */
    template <class TMessage, auto Method>
    [[nodiscard]] GroundWatch watchGround(auto &owner)
    {
        using Descriptor = nanopb::MessageDescriptor<TMessage>;
        using Owner = std::remove_reference_t<decltype(owner)>;
        static_assert(Descriptor::has_msgid(), "the message has no msgid option");
        static_assert(Descriptor::msgid() >= FIRST_COMPONENT_MESSAGE_ID,
                      "the ids below FIRST_COMPONENT_MESSAGE_ID belong to datalink");

        const GroundWatch::Deliver deliver =
            [](void *target, NodeId source, std::span<const std::uint8_t> payload) {
                TMessage message{};
                pb_istream_t stream = pb_istream_from_buffer(payload.data(), payload.size());
                if (!pb_decode(&stream, Descriptor::fields(), &message))
                {
                    return GroundWatch::DeliverResult::MALFORMED;
                }
                const TakeResult taken = (static_cast<Owner *>(target)->*Method)(source, message);
                return taken == TakeResult::OK ? GroundWatch::DeliverResult::OK
                                               : GroundWatch::DeliverResult::NO_ROOM;
            };
        return GroundWatch{*this, Descriptor::msgid(), &owner, deliver};
    }

    /**
     * @brief Make the receiver of the reliable delivery of a message type, on any node, bound to
     *        a method of its owner
     * @note At start-up, once the manager is started: the receiver is a member of its owner, made
     *       with it, from the receiver returned. A type already received is logged as an error,
     *       and the new receiver is never called: ReliableReceiver::isLinked() tells.
     * @tparam TMessage The structure nanopb makes of the message, with a msgid of a component
     * @tparam Method `TakeResult (Owner::*)(NodeId source, const TMessage &message)`: called in
     *                the thread of datalink, with no lock of datalink held, once for each record
     *                of the type; the record is acknowledged once it answers OK. A payload that
     *                does not decode is counted in NodeLayerCounters::malformed, not logged, and
     *                acknowledged.
     * @param owner The object whose method is called; must outlive the receiver
     * @param streams The places of the streams received, one per node that may send the type
     *                (ReliableReceiverBuffers); must outlive the receiver
     * @return The receiver, linked
     */
    template <class TMessage, auto Method>
    [[nodiscard]] ReliableReceiver receiveReliable(auto &owner,
                                                   std::span<ReliableReceiveState> streams)
    {
        using Descriptor = nanopb::MessageDescriptor<TMessage>;
        using Owner = std::remove_reference_t<decltype(owner)>;
        static_assert(Descriptor::has_msgid(), "the message has no msgid option");
        static_assert(Descriptor::msgid() >= FIRST_COMPONENT_MESSAGE_ID,
                      "the ids below FIRST_COMPONENT_MESSAGE_ID belong to datalink");

        const ReliableReceiver::Deliver deliver =
            [](void *target, NodeId source, std::span<const std::uint8_t> payload) {
                TMessage message{};
                pb_istream_t stream = pb_istream_from_buffer(payload.data(), payload.size());
                if (!pb_decode(&stream, Descriptor::fields(), &message))
                {
                    return ReliableReceiver::DeliverResult::MALFORMED;
                }
                const TakeResult taken = (static_cast<Owner *>(target)->*Method)(source, message);
                return taken == TakeResult::OK ? ReliableReceiver::DeliverResult::OK
                                               : ReliableReceiver::DeliverResult::NO_ROOM;
            };
        // Made in the place of the caller: never copied nor moved.
        return ReliableReceiver{*this, Descriptor::msgid(), &owner, deliver, streams};
    }

    /**
     * @brief Link a service, after those linked before it, unless a service of the same claim is
     * @note From any thread but an interrupt, at start-up, once the manager is started: the
     *       service is a member of its owner, made with it, neither copied nor moved, and not
     *       destroyed while the manager runs. It is not told of the nodes already heard:
     *       AbsDatalinkServicePort::forEachNodeOf() gives them.
     * @param link The link of the service, with its claim; kept until unlinkService()
     * @return OK, or CLAIMED: then logged as an error, and the service is never called
     */
    [[nodiscard]] LinkServiceResult linkService(ServiceLink &link);

    /**
     * @brief Unlink a service; nothing if it is not linked
     * @note From any thread but an interrupt, never from a method of the service.
     * @param link The link of the service
     */
    void unlinkService(ServiceLink &link);

    /**
     * @brief Get the display offset a node announces
     * @param node The identity of the node
     * @return The offset of its last announcement; none when it does not know it, or when the
     *         node is not in the table
     */
    [[nodiscard]] std::optional<time::Duration> displayOffsetOf(NodeId node) const;

    /**
     * @brief Get the type of a node
     * @param node The identity of the node
     * @return Its type; none when the node is not in the table
     */
    [[nodiscard]] std::optional<NodeType> typeOf(NodeId node) const;

    /**
     * @brief Get what this node is
     * @return The identity given to the constructor
     */
    [[nodiscard]] const NodeIdentity &self() const;

    /**
     * @brief Get what datalink dropped or refused, layer by layer
     * @note From any thread; the counts of each layer are read under the lock.
     * @return The counts since the manager was made
     */
    [[nodiscard]] DatalinkCounters counters() const;

    /**
     * @brief Do the work of a turn: tell the new node watches, give the blocks received to their
     *        link layer, the messages sent to the node layer, the records kept to the backend,
     *        run process() of each service, the acknowledgements due on a backend, then run
     *        process() of every layer; called by the driver, in its thread
     * @note Takes at most RECEIVED_FRAMES blocks and OUTGOING_FRAMES messages, so that blocks
     *       that keep coming leave room for the rest; with some left, it asks another turn.
     */
    void onWakeUp() override;

  private:
    friend class MessageWatch;
    friend class NodeWatch;
    friend class GroundWatch;
    friend class GroundSenderBase;

    /**
     * @brief A link as its link layer sees it, and the listener of the link: it releases the lock
     *        of the manager around each block sent, and queues each block received for the
     *        thread with the index of its link
     * @note Bound once, by the constructor of the manager. The manager starts and stops the link
     *       itself, with the port as its listener: start() and stop() of the port are not used.
     */
    class LinkPort final : public AbsLink, public AbsLinkListener
    {
      public:
        LinkPort() = default;
        ~LinkPort() override = default;
        LinkPort(const LinkPort &) = delete;
        LinkPort(LinkPort &&) = delete;
        LinkPort &operator=(const LinkPort &) = delete;
        LinkPort &operator=(LinkPort &&) = delete;

        /**
         * @brief Bind the port to its manager and its link
         * @param manager The manager
         * @param link The link
         * @param index The index of the link in the node
         */
        void bind(DatalinkManager &manager, AbsLink &link, std::uint8_t index);

        /** @brief Not used: answers OK, and starts nothing */
        [[nodiscard]] StartResult start(AbsLinkListener &listener) override;

        /** @brief Not used: stops nothing */
        void stop() override;

        /** @brief Gives the block to the link, the lock of the manager released meanwhile */
        [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> block) override;

        /** @brief The fixed neighbour of the link */
        [[nodiscard]] std::optional<Neighbour> fixedNeighbour() const override;

        /** @brief The counts of the link */
        [[nodiscard]] TransportCounters counters() const override;

        /** @brief Queues the block for the thread, with the index of the link */
        void onFrame(Neighbour from, std::span<const std::uint8_t> frame) override;

        /**
         * @brief Get the link
         * @return The link bound
         */
        [[nodiscard]] AbsLink &link() const;

      private:
        DatalinkManager *m_manager{nullptr};
        AbsLink *m_link{nullptr};
        std::uint8_t m_index{0};
    };

    /** @brief What calls the watch of a message type, copied under the lock */
    struct MessageCall
    {
        void *owner;                   ///< The owner of the watch
        MessageWatch::Deliver deliver; ///< Calls its method
    };

    /** @brief What calls the watch of the records of a type, copied under the lock */
    struct GroundCall
    {
        void *owner;                  ///< The owner of the watch
        GroundWatch::Deliver deliver; ///< Calls its method
    };

    /** @brief Queue an envelope encoded with its delivery for the thread; see send() */
    [[nodiscard]] SendResult queueMessage(const Envelope &envelope, Delivery delivery);

    /** @brief Queue a block received by a link for the thread; from its port */
    void receive(std::uint8_t link, Neighbour from, std::span<const std::uint8_t> block);

    /** @brief Keep a record of a sender; see GroundSenderBase::push() */
    [[nodiscard]] GroundSendResult pushGround(GroundSenderBase &sender,
                                              std::span<const std::uint8_t> payload);

    /** @brief Called by the Timer, in the context of the time: wakes the thread up */
    void onTick();

    /** @brief Link a message watch, unless its type is watched; from its constructor */
    void linkWatch(MessageWatch &watch);
    /** @brief Unlink a message watch; from its destructor */
    void unlinkWatch(MessageWatch &watch);
    /** @brief Link a ground watch, unless its type is watched; from its constructor */
    void linkWatch(GroundWatch &watch);
    /** @brief Unlink a ground watch; from its destructor */
    void unlinkWatch(GroundWatch &watch);
    /** @brief Link a node watch, to be told of the nodes heard; from its constructor */
    void linkWatch(NodeWatch &watch);
    /** @brief Unlink a node watch; from its destructor */
    void unlinkWatch(NodeWatch &watch);
    /** @brief Link a sender, unless its type is sent; from its constructor */
    void linkSender(GroundSenderBase &sender);
    /** @brief Unlink a sender; from its destructor */
    void unlinkSender(GroundSenderBase &sender);

    /** @brief Tell each node watch made since the last turn of the nodes of its type heard */
    void introduceNodeWatches();
    /** @brief Start the layers, at the first turn; the lock held */
    void startLayers(time::TimePoint<time::SystemClock> now);
    /** @brief Give the blocks queued to their link layer; true when some may be left */
    [[nodiscard]] bool receiveBlocks(time::TimePoint<time::SystemClock> now);
    /** @brief Give the messages queued to the node layer; true when some may be left */
    [[nodiscard]] bool sendMessages(time::TimePoint<time::SystemClock> now);
    /** @brief Offer the records due of each sender to the node layer; the lock held */
    void runGroundSenders(time::TimePoint<time::SystemClock> now);
    /** @brief Send one record to the backend if the first hop has room; true when sent */
    [[nodiscard]] bool sendRecord(const ReliableRecordView &record,
                                  time::TimePoint<time::SystemClock> now);
    /** @brief Send the acknowledgement of a stream received to its sender */
    void sendGroundAck(NodeId source,
                       std::uint32_t senderStart,
                       std::uint32_t messageId,
                       std::uint32_t upTo,
                       std::uint64_t above,
                       time::TimePoint<time::SystemClock> now);

    // AbsDatalinkServicePort: see where each may be called there.
    [[nodiscard]] NodeLayer::SendResult sendFromService(
        const Destination &destination,
        std::uint32_t messageId,
        Delivery delivery,
        std::span<const std::uint8_t> payload,
        time::TimePoint<time::SystemClock> now) override;
    [[nodiscard]] bool hasRoomTowards(NodeId node) const override;
    [[nodiscard]] bool isHeard(NodeId node) const override;
    void callUnlocked(void *context, CallOut call) override;
    void countMalformed() override;
    [[nodiscard]] bool isKnownLockHeld(NodeId node) const override;
    void forEachNodeOfLockHeld(NodeType type, void *context, NodeVisitor visit) const override;
    [[nodiscard]] bool isKnown(NodeId node) const override;
    void forEachNodeOf(NodeType type, void *context, NodeVisitor visit) const override;
    void runLocked(void *context, CallOut call) override;

    // AbsNodeLayerListener: called by the node layer, in the thread, the lock held.
    void onMessage(NodeId source,
                   std::uint32_t messageId,
                   std::span<const std::uint8_t> payload,
                   time::TimePoint<time::SystemClock> now) override;
    void onAppeared(NodeId node, NodeType type) override;
    void onLost(NodeId node, NodeType type) override;
    void onForgotten(NodeId node) override;
    void onTableFull(NodeId ignored) override;
    void onIncompatible(std::uint8_t link, Neighbour neighbour, std::uint8_t version) override;

    /** @brief Give a message to the watch of its type, if any; the lock held */
    void deliverMessage(NodeId source,
                        std::uint32_t messageId,
                        std::span<const std::uint8_t> payload);
    /** @brief Take a record of the reliable delivery, on a backend; the lock held */
    void onReliableRecord(NodeId source,
                          std::span<const std::uint8_t> payload,
                          time::TimePoint<time::SystemClock> now);
    /** @brief Take an acknowledgement of the reliable delivery from a backend; the lock held */
    void onGroundAck(NodeId source, std::span<const std::uint8_t> payload);
    /** @brief Tell each watch of a type, made before this turn, of a node; the lock held */
    void notifyNodeWatches(NodeType type, NodeId node, bool appeared);

    /** @brief Whether a node of the type backend is heard; the lock held, or in the thread */
    [[nodiscard]] bool backendHeard() const;

  private:
    time::TimeManager &m_time;
    AbsDatalinkDriver &m_driver;
    const NodeIdentity m_self;
    diag::Logger m_logger;
    /** @brief The links used: those given, or none when they are not valid */
    std::size_t m_linkCount;
    /** @brief One per link, bound by the constructor */
    std::array<LinkPort, MAX_LINKS> m_ports;
    /** @brief One per link: under the lock, run by the thread only */
    std::array<std::optional<LinkLayer>, MAX_LINKS> m_linkLayers;
    /** @brief The link layers made, for the node layer */
    std::array<LinkLayer *, MAX_LINKS> m_layerPointers{};
    /** @brief Under the lock, run by the thread only; its table is written by the thread only */
    NodeLayer m_nodeLayer;
    /** @brief Used by the thread only */
    ReliableReceiveStreams m_groundReceivers;
    /** @brief Under the lock */
    FrameQueue m_received;
    /** @brief Under the lock */
    FrameQueue m_outgoing;
    /** @brief Under the lock: the blocks dropped per link, the queue full */
    std::array<std::uint32_t, MAX_LINKS> m_receivedQueueFull{};
    /** @brief Under the lock: the blocks dropped per link, longer than BLOCK_SIZE */
    std::array<std::uint32_t, MAX_LINKS> m_oversize{};
    /** @brief Under the lock: the payloads of datalink or of a watch that do not decode, counted
     *         in NodeLayerCounters::malformed */
    std::uint32_t m_malformedPayloads{0};
    /** @brief Under the lock: the messages of a reserved id no service took */
    std::uint32_t m_notTaken{0};
    /** @brief Under the lock */
    MessageWatch *m_firstMessageWatch{nullptr};
    /** @brief Under the lock */
    GroundWatch *m_firstGroundWatch{nullptr};
    /** @brief Under the lock, as the flags of each watch */
    NodeWatch *m_firstNodeWatch{nullptr};
    /** @brief Under the lock, as the stream of each sender */
    GroundSenderBase *m_firstSender{nullptr};
    /** @brief Under the lock; its services are called by the thread only */
    ServiceList m_services;
    /** @brief Used by the thread only: the layers are started */
    bool m_layersStarted{false};
    /** @brief Used by the thread only: the table full was logged since a place was last freed */
    bool m_tableFullLogged{false};
    /** @brief Used by the thread only: a node told lost as it restarted, logged when it appears */
    std::optional<NodeId> m_restarting;
    /** @brief Last: stopped first when the manager goes */
    time::Timer m_tick;
};

} // namespace quadrille::datalink
