#include "datalink/services/datalink_manager.hpp"

#include "datalink.pb.h"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/datalink_storage.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/envelope.hpp"
#include "datalink/models/frame.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/node_entry.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/models/reliable_record_view.hpp"
#include "datalink/models/service_link.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_datalink_driver.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/frame_queue.hpp"
#include "datalink/services/ground_sender_base.hpp"
#include "datalink/services/ground_watch.hpp"
#include "datalink/services/link_layer.hpp"
#include "datalink/services/message_watch.hpp"
#include "datalink/services/node_layer.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/services/reliable_receive_streams.hpp"
#include "datalink/services/reliable_stream.hpp"
#include "datalink/services/service_list.hpp"
#include "datalink/types/delivery.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/utilities/envelope_codec.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"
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

    /** @brief The byte before the envelope of a message queued: its delivery */
    constexpr std::size_t DELIVERY_SIZE = 1;

    static_assert(DELIVERY_SIZE + LinkLayer::MAX_ENVELOPE_SIZE <= BLOCK_SIZE,
                  "a message queued is its delivery and its envelope, in a frame");
    static_assert(
        datalink_ReliableAck_size <= PAYLOAD_SIZE,
        "an acknowledgement of the reliable delivery must fit the payload of an envelope");

    /** @brief Holds the lock of a driver for its scope */
    class DriverLock
    {
      public:
        explicit DriverLock(AbsDatalinkDriver &driver)
            : m_driver(driver)
        {
            m_driver.lock();
        }
        ~DriverLock()
        {
            m_driver.unlock();
        }

        DriverLock(const DriverLock &) = delete;
        DriverLock(DriverLock &&) = delete;
        DriverLock &operator=(const DriverLock &) = delete;
        DriverLock &operator=(DriverLock &&) = delete;

      private:
        AbsDatalinkDriver &m_driver;
    };

    /** @brief Releases the lock of a driver, held around it, for its scope */
    class DriverUnlock
    {
      public:
        explicit DriverUnlock(AbsDatalinkDriver &driver)
            : m_driver(driver)
        {
            m_driver.unlock();
        }
        ~DriverUnlock()
        {
            m_driver.lock();
        }

        DriverUnlock(const DriverUnlock &) = delete;
        DriverUnlock(DriverUnlock &&) = delete;
        DriverUnlock &operator=(const DriverUnlock &) = delete;
        DriverUnlock &operator=(DriverUnlock &&) = delete;

      private:
        AbsDatalinkDriver &m_driver;
    };

    /**
     * @brief Tell whether the links and their storage can make the link layers
     * @return True for 1 to MAX_LINKS links, each given, of consistent times, with a place for a
     *         neighbour at least
     */
    bool areValid(std::span<const LinkConfig> links, const DatalinkStorage &storage)
    {
        if (links.empty() || links.size() > MAX_LINKS)
        {
            return false;
        }
        for (std::size_t i = 0; i < links.size(); ++i)
        {
            if (links[i].link == nullptr || !links[i].timing.isConsistent() ||
                storage.links.at(i).neighbours.empty())
            {
                return false;
            }
        }
        return true;
    }

    /**
     * @brief Decode a message of datalink
     * @return The message; none when the bytes are not one
     */
    template <class TMessage>
    std::optional<TMessage> decode(std::span<const std::uint8_t> payload)
    {
        TMessage message{};
        pb_istream_t stream = pb_istream_from_buffer(payload.data(), payload.size());
        if (!pb_decode(&stream, nanopb::MessageDescriptor<TMessage>::fields(), &message))
        {
            return std::nullopt;
        }
        return message;
    }
} // namespace

// ---------------------------------------------------------------------------------------------
// LinkPort

void DatalinkManager::LinkPort::bind(DatalinkManager &manager, AbsLink &link, std::uint8_t index)
{
    m_manager = &manager;
    m_link = &link;
    m_index = index;
}

AbsLink::StartResult DatalinkManager::LinkPort::start(AbsLinkListener & /*listener*/)
{
    return StartResult::OK;
}

void DatalinkManager::LinkPort::stop()
{
}

AbsLink::SendResult DatalinkManager::LinkPort::send(Neighbour to,
                                                    std::span<const std::uint8_t> block)
{
    // Called by a link layer, in the thread, the lock held: a link may give a block to a listener
    // that takes a lock, or wait for its transport.
    const DriverUnlock unlocked{m_manager->m_driver};
    return m_link->send(to, block);
}

std::optional<Neighbour> DatalinkManager::LinkPort::fixedNeighbour() const
{
    return m_link->fixedNeighbour();
}

TransportCounters DatalinkManager::LinkPort::counters() const
{
    return m_link->counters();
}

void DatalinkManager::LinkPort::onFrame(Neighbour from, std::span<const std::uint8_t> frame)
{
    m_manager->receive(m_index, from, frame);
}

AbsLink &DatalinkManager::LinkPort::link() const
{
    return *m_link;
}

// ---------------------------------------------------------------------------------------------
// DatalinkManager

DatalinkManager::DatalinkManager(time::TimeManager &time,
                                 diag::DiagManager &diag,
                                 AbsDatalinkDriver &driver,
                                 std::span<const LinkConfig> links,
                                 NodeIdentity self,
                                 DatalinkStorage storage)
    : m_time(time),
      m_driver(driver),
      m_self(self),
      m_logger(diag.createLogger("datalink")),
      m_linkCount(areValid(links, storage) ? links.size() : 0),
      m_nodeLayer(
          self, std::span<LinkLayer *const>(m_layerPointers.data(), m_linkCount), storage.nodes),
      m_groundReceivers(storage.groundReceivers),
      m_received(storage.received),
      m_outgoing(storage.outgoing),
      m_tick(time.createTimer<time::SystemClock, &DatalinkManager::onTick>(*this))
{
    // The node layer keeps the span of the pointers only: they are set before it is started.
    for (std::size_t i = 0; i < m_linkCount; ++i)
    {
        const auto index = static_cast<std::uint8_t>(i);
        m_ports.at(i).bind(*this, *links[i].link, index);
        m_layerPointers.at(i) = &m_linkLayers.at(i).emplace(index,
                                                            m_ports.at(i),
                                                            links[i].timing,
                                                            self.start,
                                                            storage.links.at(i));
    }
}

DatalinkManager::~DatalinkManager()
{
    stop();
}

bool DatalinkManager::init()
{
    if (m_linkCount == 0)
    {
        m_logger.error() << "the links are not valid: 1 to " << MAX_LINKS
                         << " links, of consistent times, each with a place for a neighbour";
        return false;
    }
    const AbsDatalinkDriver::StartResult driverStarted = m_driver.start(*this);
    if (driverStarted != AbsDatalinkDriver::StartResult::OK)
    {
        m_logger.error() << "the thread did not start: " << static_cast<unsigned>(driverStarted);
        return false;
    }
    for (std::size_t i = 0; i < m_linkCount; ++i)
    {
        const AbsLink::StartResult linkStarted = m_ports.at(i).link().start(m_ports.at(i));
        if (linkStarted != AbsLink::StartResult::OK)
        {
            m_driver.stop();
            for (std::size_t started = 0; started < i; ++started)
            {
                m_ports.at(started).link().stop();
            }
            m_logger.error() << "link " << i
                             << " did not start: " << static_cast<unsigned>(linkStarted);
            return false;
        }
    }
    m_tick.start(TICK_PERIOD);
    // The first turn starts the layers: the fixed neighbours are greeted at once.
    m_driver.wakeUp();
    return true;
}

void DatalinkManager::stop()
{
    m_tick.stop();
    // The thread first: once it is stopped, nothing gives a block to a link stopped.
    m_driver.stop();
    for (std::size_t i = 0; i < m_linkCount; ++i)
    {
        m_ports.at(i).link().stop();
    }
}

std::optional<time::Duration> DatalinkManager::displayOffsetOf(NodeId node) const
{
    const DriverLock lock{m_driver};
    const NodeEntry *entry = m_nodeLayer.nodes().find(node);
    return entry == nullptr ? std::nullopt : entry->displayOffset;
}

std::optional<NodeType> DatalinkManager::typeOf(NodeId node) const
{
    const DriverLock lock{m_driver};
    const NodeEntry *entry = m_nodeLayer.nodes().find(node);
    return entry == nullptr ? std::nullopt : std::optional{entry->type};
}

const NodeIdentity &DatalinkManager::self() const
{
    return m_self;
}

DatalinkCounters DatalinkManager::counters() const
{
    DatalinkCounters counters;
    // The links count their own drops, read without the lock: no link is called under it.
    for (std::size_t i = 0; i < m_linkCount; ++i)
    {
        counters.transport.at(i) = m_ports.at(i).counters();
    }
    const DriverLock lock{m_driver};
    for (std::size_t i = 0; i < m_linkCount; ++i)
    {
        counters.transport.at(i).droppedOversize += m_oversize.at(i);
        counters.link.at(i) = m_layerPointers.at(i)->counters();
        counters.receivedQueueFull.at(i) = m_receivedQueueFull.at(i);
    }
    counters.node = m_nodeLayer.counters();
    counters.node.malformed += m_malformedPayloads;
    counters.notTaken = m_notTaken;
    counters.ground = m_groundReceivers.counters();
    for (const GroundSenderBase *sender = m_firstSender; sender != nullptr; sender = sender->m_next)
    {
        counters.ground.refusedFull += sender->m_stream.counters().refusedFull;
    }
    return counters;
}

void DatalinkManager::onWakeUp()
{
    introduceNodeWatches();

    const DriverLock lock{m_driver};
    const SysTime now = m_time.now<time::SystemClock>();
    if (!m_layersStarted)
    {
        startLayers(now);
    }
    const bool blocksLeft = receiveBlocks(now);
    const bool messagesLeft = sendMessages(now);
    runGroundSenders(now);
    m_services.process(now);
    if (m_self.type == NodeType::BACKEND)
    {
        m_groundReceivers.process(
            now,
            [this, now](NodeId source,
                        std::uint32_t senderStart,
                        std::uint32_t messageId,
                        std::uint32_t upTo,
                        std::uint64_t above) {
                sendGroundAck(source, senderStart, messageId, upTo, above, now);
            });
    }
    // After the blocks and the messages of the turn: they may bring a deadline earlier. The
    // times returned are not used: the tick wakes the thread at least every TICK_PERIOD.
    static_cast<void>(m_nodeLayer.process(now, m_time.displayOffset()));
    for (std::size_t i = 0; i < m_linkCount; ++i)
    {
        static_cast<void>(m_layerPointers.at(i)->process(now));
    }
    if (blocksLeft || messagesLeft)
    {
        m_driver.wakeUp();
    }
}

DatalinkManager::SendResult DatalinkManager::queueMessage(const Envelope &envelope,
                                                          Delivery delivery)
{
    std::array<std::uint8_t, BLOCK_SIZE> bytes{};
    bytes.front() = static_cast<std::uint8_t>(delivery);
    const std::size_t size =
        codec::encodeEnvelope(envelope, std::span(bytes).subspan(DELIVERY_SIZE));
    if (size == 0)
    {
        return SendResult::TOO_LARGE;
    }
    {
        const DriverLock lock{m_driver};
        if (envelope.destination.isNode() &&
            m_nodeLayer.nodes().find(envelope.destination.node()) == nullptr)
        {
            return SendResult::UNKNOWN_NODE;
        }
        if (m_outgoing.push(Neighbour{}, std::span(bytes).first(DELIVERY_SIZE + size)) !=
            FrameQueue::PushResult::OK)
        {
            return SendResult::QUEUE_FULL;
        }
    }
    m_driver.wakeUp();
    return SendResult::OK;
}

void DatalinkManager::receive(std::uint8_t link,
                              Neighbour from,
                              std::span<const std::uint8_t> block)
{
    FrameQueue::PushResult pushed = FrameQueue::PushResult::OK;
    {
        const DriverLock lock{m_driver};
        pushed = m_received.push(from, block, link);
        if (pushed == FrameQueue::PushResult::FULL)
        {
            ++m_receivedQueueFull.at(link);
        }
        else if (pushed == FrameQueue::PushResult::TOO_LARGE)
        {
            ++m_oversize.at(link);
        }
    }
    if (pushed == FrameQueue::PushResult::OK)
    {
        m_driver.wakeUp();
    }
}

GroundSendResult DatalinkManager::pushGround(GroundSenderBase &sender,
                                             std::span<const std::uint8_t> payload)
{
    ReliableStream::PushResult pushed = ReliableStream::PushResult::FULL;
    {
        const DriverLock lock{m_driver};
        if (!sender.m_linked)
        {
            return GroundSendResult::BUFFER_FULL;
        }
        pushed = sender.m_stream.push(payload);
    }
    switch (pushed)
    {
        case ReliableStream::PushResult::OK:
            m_driver.wakeUp();
            return GroundSendResult::OK;
        case ReliableStream::PushResult::TOO_LARGE:
            return GroundSendResult::TOO_LARGE;
        case ReliableStream::PushResult::FULL:
            break;
    }
    return GroundSendResult::BUFFER_FULL;
}

void DatalinkManager::onTick()
{
    m_driver.wakeUp();
}

void DatalinkManager::linkWatch(MessageWatch &watch)
{
    bool watched = false;
    {
        const DriverLock lock{m_driver};
        for (const MessageWatch *other = m_firstMessageWatch; other != nullptr;
             other = other->m_next)
        {
            watched = watched || other->m_messageId == watch.m_messageId;
        }
        if (!watched)
        {
            watch.m_manager = this;
            watch.m_next = m_firstMessageWatch;
            m_firstMessageWatch = &watch;
        }
    }
    if (watched)
    {
        m_logger.error() << "message " << watch.m_messageId
                         << " already watched: the new watch is never called";
    }
}

void DatalinkManager::unlinkWatch(MessageWatch &watch)
{
    const DriverLock lock{m_driver};
    MessageWatch **link = &m_firstMessageWatch;
    while (*link != nullptr && *link != &watch)
    {
        link = &(*link)->m_next;
    }
    if (*link != nullptr)
    {
        *link = watch.m_next;
    }
}

void DatalinkManager::linkWatch(GroundWatch &watch)
{
    bool watched = false;
    {
        const DriverLock lock{m_driver};
        for (const GroundWatch *other = m_firstGroundWatch; other != nullptr; other = other->m_next)
        {
            watched = watched || other->m_messageId == watch.m_messageId;
        }
        if (!watched)
        {
            watch.m_manager = this;
            watch.m_next = m_firstGroundWatch;
            m_firstGroundWatch = &watch;
        }
    }
    if (watched)
    {
        m_logger.error() << "reliable records of message " << watch.m_messageId
                         << " already watched: the new watch is never called";
    }
}

void DatalinkManager::unlinkWatch(GroundWatch &watch)
{
    const DriverLock lock{m_driver};
    GroundWatch **link = &m_firstGroundWatch;
    while (*link != nullptr && *link != &watch)
    {
        link = &(*link)->m_next;
    }
    if (*link != nullptr)
    {
        *link = watch.m_next;
    }
}

void DatalinkManager::linkWatch(NodeWatch &watch)
{
    {
        const DriverLock lock{m_driver};
        // Last: the watches are told in the order they were made.
        NodeWatch **link = &m_firstNodeWatch;
        while (*link != nullptr)
        {
            link = &(*link)->m_next;
        }
        *link = &watch;
    }
    // The thread tells it of the nodes already heard.
    m_driver.wakeUp();
}

void DatalinkManager::unlinkWatch(NodeWatch &watch)
{
    const DriverLock lock{m_driver};
    NodeWatch **link = &m_firstNodeWatch;
    while (*link != nullptr && *link != &watch)
    {
        link = &(*link)->m_next;
    }
    if (*link != nullptr)
    {
        *link = watch.m_next;
    }
}

void DatalinkManager::linkSender(GroundSenderBase &sender)
{
    bool sent = false;
    {
        const DriverLock lock{m_driver};
        for (const GroundSenderBase *other = m_firstSender; other != nullptr; other = other->m_next)
        {
            sent = sent || other->m_stream.messageId() == sender.m_stream.messageId();
        }
        if (!sent)
        {
            sender.m_linked = true;
            sender.m_next = m_firstSender;
            m_firstSender = &sender;
        }
    }
    if (sent)
    {
        m_logger.error() << "reliable records of message " << sender.m_stream.messageId()
                         << " already sent: the new sender never sends";
    }
}

void DatalinkManager::unlinkSender(GroundSenderBase &sender)
{
    const DriverLock lock{m_driver};
    GroundSenderBase **link = &m_firstSender;
    while (*link != nullptr && *link != &sender)
    {
        link = &(*link)->m_next;
    }
    if (*link != nullptr)
    {
        *link = sender.m_next;
    }
    sender.m_linked = false;
}

DatalinkManager::LinkServiceResult DatalinkManager::linkService(ServiceLink &link)
{
    ServiceList::LinkResult linked = ServiceList::LinkResult::OK;
    {
        const DriverLock lock{m_driver};
        linked = m_services.link(link);
    }
    if (linked == ServiceList::LinkResult::CLAIMED)
    {
        m_logger.error() << "service of kind " << static_cast<unsigned>(link.claim.kind)
                         << " and message " << link.claim.messageId
                         << " already linked: the new service is never called";
        return LinkServiceResult::CLAIMED;
    }
    return LinkServiceResult::OK;
}

void DatalinkManager::unlinkService(ServiceLink &link)
{
    const DriverLock lock{m_driver};
    m_services.unlink(link);
}

void DatalinkManager::introduceNodeWatches()
{
    for (;;)
    {
        NodeWatch::Notify notify = nullptr;
        void *owner = nullptr;
        NodeType type{};
        {
            const DriverLock lock{m_driver};
            NodeWatch *watch = m_firstNodeWatch;
            while (watch != nullptr && !watch->m_new)
            {
                watch = watch->m_next;
            }
            if (watch == nullptr)
            {
                return;
            }
            watch->m_new = false;
            notify = watch->m_onAppeared;
            owner = watch->m_owner;
            type = watch->m_type;
        }
        // The table is written by this thread only: read without the lock.
        m_nodeLayer.nodes().forEachHeard(type, [notify, owner](const NodeEntry &entry) {
            notify(owner, entry.id);
        });
    }
}

void DatalinkManager::startLayers(SysTime now)
{
    m_layersStarted = true;
    m_nodeLayer.start(*this);
    for (std::size_t i = 0; i < m_linkCount; ++i)
    {
        m_layerPointers.at(i)->start(m_nodeLayer, now);
    }
}

bool DatalinkManager::receiveBlocks(SysTime now)
{
    // At most RECEIVED_FRAMES per turn, so that blocks that keep coming leave room for the rest
    // of the work; the next turn takes those left.
    for (std::size_t i = 0; i < RECEIVED_FRAMES; ++i)
    {
        const std::optional<Frame> frame = m_received.pop();
        if (!frame.has_value())
        {
            return false;
        }
        if (frame->link < m_linkCount)
        {
            m_layerPointers.at(frame->link)
                ->onBlock(frame->from, std::span(frame->bytes).first(frame->size), now);
        }
    }
    return true;
}

bool DatalinkManager::sendMessages(SysTime now)
{
    for (std::size_t i = 0; i < OUTGOING_FRAMES; ++i)
    {
        const std::optional<Frame> frame = m_outgoing.pop();
        if (!frame.has_value())
        {
            return false;
        }
        // Encoded by send(): decoded again for the node layer.
        const auto delivery = static_cast<Delivery>(frame->bytes.front());
        const std::optional<Envelope> envelope = codec::decodeEnvelope(
            std::span(frame->bytes).first(frame->size).subspan(DELIVERY_SIZE));
        if (envelope.has_value())
        {
            // What the node layer drops, it counts.
            static_cast<void>(
                m_nodeLayer.send(envelope->destination,
                                 envelope->messageId,
                                 delivery,
                                 std::span(envelope->payload).first(envelope->payloadSize),
                                 now));
        }
    }
    return true;
}

void DatalinkManager::runGroundSenders(SysTime now)
{
    const bool heard = backendHeard();
    // The lock is released while a record goes to a link: a GroundSenderBase::push() of another
    // thread then keeps its record past the newest one, in a place no record held uses, and the
    // stream offers it in the same call. The senders are not unlinked while the manager runs.
    for (GroundSenderBase *sender = m_firstSender; sender != nullptr; sender = sender->m_next)
    {
        sender->m_stream.process(now, heard, [this, now](const ReliableRecordView &record) {
            return sendRecord(record, now);
        });
    }
}

bool DatalinkManager::sendRecord(const ReliableRecordView &record, SysTime now)
{
    // Only into the room of the first hop: a backlog drains at its pace, and is not dropped by a
    // full window.
    if (!m_nodeLayer.hasRoomTowards(NodeType::BACKEND))
    {
        return false;
    }
    datalink_ReliableRecord message = datalink_ReliableRecord_init_zero;
    message.sender_start = record.senderStart;
    message.number = record.number;
    message.oldest_held = record.oldestHeld;
    message.message_id = record.messageId;
    message.payload.size = static_cast<pb_size_t>(record.payload.size());
    std::ranges::copy(record.payload, std::span(message.payload.bytes).begin());

    std::array<std::uint8_t, PAYLOAD_SIZE> bytes{};
    pb_ostream_t stream = pb_ostream_from_buffer(bytes.data(), bytes.size());
    // Always fits: datalink_ReliableRecord_size <= PAYLOAD_SIZE.
    if (!pb_encode(&stream, datalink_ReliableRecord_fields, &message))
    {
        return false;
    }
    return m_nodeLayer.send(Destination::EveryNodeOf(NodeType::BACKEND),
                            RELIABLE_RECORD_ID,
                            Delivery::ACKED,
                            std::span(bytes).first(stream.bytes_written),
                            now) == NodeLayer::SendResult::OK;
}

void DatalinkManager::sendGroundAck(NodeId source,
                                    std::uint32_t senderStart,
                                    std::uint32_t messageId,
                                    std::uint32_t upTo,
                                    std::uint64_t above,
                                    SysTime now)
{
    datalink_ReliableAck ack = datalink_ReliableAck_init_zero;
    ack.sender_start = senderStart;
    ack.message_id = messageId;
    ack.up_to = upTo;
    ack.above = above;
    std::array<std::uint8_t, PAYLOAD_SIZE> bytes{};
    pb_ostream_t stream = pb_ostream_from_buffer(bytes.data(), bytes.size());
    if (!pb_encode(&stream, datalink_ReliableAck_fields, &ack))
    {
        return;
    }
    // An acknowledgement lost is sent again at the next record of its stream, a duplicate.
    static_cast<void>(m_nodeLayer.send(Destination::ToNode(source),
                                       RELIABLE_ACK_ID,
                                       Delivery::ACKED,
                                       std::span(bytes).first(stream.bytes_written),
                                       now));
}

NodeLayer::SendResult DatalinkManager::sendFromService(const Destination &destination,
                                                       std::uint32_t messageId,
                                                       Delivery delivery,
                                                       std::span<const std::uint8_t> payload,
                                                       SysTime now)
{
    return m_nodeLayer.send(destination, messageId, delivery, payload, now);
}

bool DatalinkManager::hasRoomTowards(NodeId node) const
{
    return m_nodeLayer.hasRoomTowards(node);
}

bool DatalinkManager::isHeard(NodeId node) const
{
    const NodeEntry *entry = m_nodeLayer.nodes().find(node);
    return entry != nullptr && !entry->lost;
}

void DatalinkManager::callUnlocked(void *context, CallOut call)
{
    const DriverUnlock unlocked{m_driver};
    call(context);
}

void DatalinkManager::countMalformed()
{
    ++m_malformedPayloads;
}

bool DatalinkManager::isKnownLockHeld(NodeId node) const
{
    return m_nodeLayer.nodes().find(node) != nullptr;
}

void DatalinkManager::forEachNodeOfLockHeld(NodeType type, void *context, NodeVisitor visit) const
{
    m_nodeLayer.nodes().forEachOf(type, [context, visit](const NodeEntry &entry) {
        visit(context, entry.id, entry.lost);
    });
}

bool DatalinkManager::isKnown(NodeId node) const
{
    const DriverLock lock{m_driver};
    return isKnownLockHeld(node);
}

void DatalinkManager::forEachNodeOf(NodeType type, void *context, NodeVisitor visit) const
{
    const DriverLock lock{m_driver};
    forEachNodeOfLockHeld(type, context, visit);
}

void DatalinkManager::runLocked(void *context, CallOut call)
{
    {
        const DriverLock lock{m_driver};
        call(context);
    }
    m_driver.wakeUp();
}

void DatalinkManager::onMessage(NodeId source,
                                std::uint32_t messageId,
                                std::span<const std::uint8_t> payload,
                                SysTime now)
{
    if (messageId >= FIRST_COMPONENT_MESSAGE_ID)
    {
        deliverMessage(source, messageId, payload);
        return;
    }
    // The announcement stays in the node layer: the ids above it are offered to the services.
    if (messageId <= ANNOUNCEMENT_ID || m_services.offer(source, messageId, payload, now))
    {
        return;
    }
    // Counted, not logged: anything that reaches a link could flood the logs.
    ++m_notTaken;
    // What no service took of the reliable delivery goes to the ground code, until it is a
    // service.
    if (messageId == RELIABLE_RECORD_ID)
    {
        onReliableRecord(source, payload, now);
    }
    else if (messageId == RELIABLE_ACK_ID)
    {
        onGroundAck(source, payload);
    }
}

void DatalinkManager::onAppeared(NodeId node, NodeType type)
{
    if (type == NodeType::BACKEND)
    {
        // Every record held goes again to the backend: new, or started again.
        for (GroundSenderBase *sender = m_firstSender; sender != nullptr; sender = sender->m_next)
        {
            sender->m_stream.onTargetAppeared();
        }
    }
    const bool restarted = m_restarting == node;
    m_restarting.reset();
    {
        const DriverUnlock unlocked{m_driver};
        m_logger.info() << (restarted ? "node restarted: " : "node appeared: ")
                        << nodeTypeName(type) << ' ' << NodeIdText{node}.text();
    }
    notifyNodeWatches(type, node, true);
    m_services.tellAppeared(node, type);
}

void DatalinkManager::onLost(NodeId node, NodeType type)
{
    // A node that restarted with no loss is told lost with its entry already of its new start,
    // and not lost: it appears at once, and is logged then, as restarted.
    const NodeEntry *entry = m_nodeLayer.nodes().find(node);
    if (entry != nullptr && !entry->lost)
    {
        m_restarting = node;
    }
    else
    {
        const DriverUnlock unlocked{m_driver};
        m_logger.info() << "node lost: " << nodeTypeName(type) << ' ' << NodeIdText{node}.text();
    }
    notifyNodeWatches(type, node, false);
    m_services.tellLost(node, type);
}

void DatalinkManager::onForgotten(NodeId node)
{
    // Its records start again at the oldest it holds, if it comes back.
    m_groundReceivers.forget(node);
    // A place was taken again: a node ignored for a full table is logged again.
    m_tableFullLogged = false;
    m_services.tellForgotten(node);
}

void DatalinkManager::onTableFull(NodeId ignored)
{
    // Told at each announcement of the node ignored: logged once until a place is freed.
    if (m_tableFullLogged)
    {
        return;
    }
    m_tableFullLogged = true;
    const DriverUnlock unlocked{m_driver};
    m_logger.error() << "table full: node " << NodeIdText{ignored}.text() << " ignored";
}

void DatalinkManager::onIncompatible(std::uint8_t link, Neighbour neighbour, std::uint8_t version)
{
    // Told once per neighbour by its link layer, until it greets with the same version.
    const DriverUnlock unlocked{m_driver};
    m_logger.warning() << "neighbour " << NodeIdText{neighbour}.text() << " of link "
                       << static_cast<unsigned>(link) << " speaks version "
                       << static_cast<unsigned>(version) << ", not "
                       << static_cast<unsigned>(PROTOCOL_VERSION) << ": refused";
}

void DatalinkManager::deliverMessage(NodeId source,
                                     std::uint32_t messageId,
                                     std::span<const std::uint8_t> payload)
{
    std::optional<MessageCall> call;
    for (const MessageWatch *watch = m_firstMessageWatch; watch != nullptr; watch = watch->m_next)
    {
        if (watch->m_messageId == messageId)
        {
            call = MessageCall{.owner = watch->m_owner, .deliver = watch->m_deliver};
            break;
        }
    }
    if (!call.has_value())
    {
        return;
    }
    // The payload is in the envelope the node layer decoded, which nothing else touches.
    MessageWatch::DeliverResult delivered = MessageWatch::DeliverResult::OK;
    {
        const DriverUnlock unlocked{m_driver};
        delivered = call->deliver(call->owner, source, payload);
    }
    // Counted, not logged: anything that reaches a link could flood the logs.
    if (delivered == MessageWatch::DeliverResult::MALFORMED)
    {
        ++m_malformedPayloads;
    }
}

void DatalinkManager::onReliableRecord(NodeId source,
                                       std::span<const std::uint8_t> payload,
                                       SysTime now)
{
    if (m_self.type != NodeType::BACKEND)
    {
        return;
    }
    const std::optional<datalink_ReliableRecord> message = decode<datalink_ReliableRecord>(payload);
    if (!message.has_value())
    {
        ++m_malformedPayloads;
        return;
    }
    const ReliableRecordView record{
        .senderStart = message->sender_start,
        .number = message->number,
        .oldestHeld = message->oldest_held,
        .messageId = message->message_id,
        .payload = std::span(message->payload.bytes).first(message->payload.size),
    };
    switch (m_groundReceivers.accept(source, record))
    {
        case ReliableReceiveStreams::Accept::DELIVER:
            break;
        case ReliableReceiveStreams::Accept::DUPLICATE:
            m_groundReceivers.markDuplicate(source, record, now);
            return;
        case ReliableReceiveStreams::Accept::TOO_FAR:
        case ReliableReceiveStreams::Accept::NO_PLACE:
            return; // counted: it comes again
    }

    std::optional<GroundCall> call;
    for (const GroundWatch *watch = m_firstGroundWatch; watch != nullptr; watch = watch->m_next)
    {
        if (watch->m_messageId == record.messageId)
        {
            call = GroundCall{.owner = watch->m_owner, .deliver = watch->m_deliver};
            break;
        }
    }
    // No watch yet: not acknowledged, the record comes again after RELIABLE_RETRY.
    if (!call.has_value())
    {
        return;
    }
    GroundWatch::DeliverResult delivered = GroundWatch::DeliverResult::OK;
    {
        const DriverUnlock unlocked{m_driver};
        delivered = call->deliver(call->owner, source, record.payload);
    }
    // Counted, not logged: anything that reaches a link could flood the logs.
    if (delivered == GroundWatch::DeliverResult::MALFORMED)
    {
        ++m_malformedPayloads;
    }
    // A record that does not decode is taken all the same: it would never decode.
    if (delivered != GroundWatch::DeliverResult::NO_ROOM)
    {
        m_groundReceivers.markTaken(source, record, now);
    }
}

void DatalinkManager::onGroundAck(NodeId source, std::span<const std::uint8_t> payload)
{
    // Only a backend acknowledges the records.
    const NodeEntry *entry = m_nodeLayer.nodes().find(source);
    if (entry == nullptr || entry->type != NodeType::BACKEND)
    {
        return;
    }
    const std::optional<datalink_ReliableAck> ack = decode<datalink_ReliableAck>(payload);
    if (!ack.has_value())
    {
        ++m_malformedPayloads;
        return;
    }
    for (GroundSenderBase *sender = m_firstSender; sender != nullptr; sender = sender->m_next)
    {
        if (sender->m_stream.messageId() == ack->message_id)
        {
            sender->m_stream.onAck(ack->sender_start, ack->up_to, ack->above);
            return;
        }
    }
}

void DatalinkManager::notifyNodeWatches(NodeType type, NodeId node, bool appeared)
{
    // Each watch of the type is marked, then called once with the lock released: a watch made or
    // destroyed meanwhile does not disturb the others. A watch made since this turn started is
    // told of the node when it is introduced.
    for (NodeWatch *watch = m_firstNodeWatch; watch != nullptr; watch = watch->m_next)
    {
        watch->m_pending = watch->m_type == type && !watch->m_new;
    }
    for (;;)
    {
        NodeWatch *watch = m_firstNodeWatch;
        while (watch != nullptr && !watch->m_pending)
        {
            watch = watch->m_next;
        }
        if (watch == nullptr)
        {
            return;
        }
        watch->m_pending = false;
        const NodeWatch::Notify notify = appeared ? watch->m_onAppeared : watch->m_onLost;
        void *const owner = watch->m_owner;
        const DriverUnlock unlocked{m_driver};
        notify(owner, node);
    }
}

bool DatalinkManager::backendHeard() const
{
    bool heard = false;
    m_nodeLayer.nodes().forEachHeard(NodeType::BACKEND,
                                     [&heard](const NodeEntry &) { heard = true; });
    return heard;
}

} // namespace quadrille::datalink
