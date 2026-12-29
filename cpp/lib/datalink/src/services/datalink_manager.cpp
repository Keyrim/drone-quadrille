#include "datalink/services/datalink_manager.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/datalink_storage.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/envelope.hpp"
#include "datalink/models/frame.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/node_entry.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/models/route.hpp"
#include "datalink/models/service_link.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/frame_queue.hpp"
#include "datalink/services/link_layer.hpp"
#include "datalink/services/message_watch.hpp"
#include "datalink/services/node_layer.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/services/service_list.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/delivery.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/utilities/envelope_codec.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_os/clock.hpp>
#include <act_os/mutex.hpp>
#include <act_timer/timer.hpp>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <span>

namespace quadrille::datalink
{

namespace
{
    using SysTime = act::os::Clock::time_point;

    /** @brief The byte before the envelope of a message queued: its delivery */
    constexpr std::size_t DELIVERY_SIZE = 1;

    static_assert(DELIVERY_SIZE + LinkLayer::MAX_ENVELOPE_SIZE <= BLOCK_SIZE,
                  "a message queued is its delivery and its envelope, in a frame");

    /** @brief Releases a lock, held around it, for its scope, and takes it back at its end */
    class Release
    {
      public:
        explicit Release(act::os::Mutex &mutex)
            : m_mutex(mutex)
        {
            m_mutex.unlock();
        }
        ~Release()
        {
            m_mutex.lock();
        }

        Release(const Release &) = delete;
        Release(Release &&) = delete;
        Release &operator=(const Release &) = delete;
        Release &operator=(Release &&) = delete;

      private:
        act::os::Mutex &m_mutex;
    };

    /**
     * @brief Tell whether the links and their storage can make the link layers
     * @return True for 1 to MAX_LINKS links, each given, of consistent times, of a window of 1 to
     *         MAX_WINDOW, with a place for a neighbour at least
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
                links[i].window < 1 || links[i].window > MAX_WINDOW ||
                storage.links.at(i).neighbours.empty())
            {
                return false;
            }
        }
        return true;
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

void DatalinkManager::LinkPort::receivePending()
{
}

AbsLink::SendResult DatalinkManager::LinkPort::send(Neighbour to,
                                                    std::span<const std::uint8_t> block)
{
    // Called by a link layer, in the thread, the lock held: a link may give a block to a listener
    // that takes a lock, or wait for its transport.
    const Release released{m_manager->m_mutex};
    return m_link->send(to, block);
}

AbsLink::SendResult DatalinkManager::LinkPort::broadcast(std::span<const std::uint8_t> block)
{
    // As send(): called by a link layer, in the thread, the lock held.
    const Release released{m_manager->m_mutex};
    return m_link->broadcast(block);
}

std::size_t DatalinkManager::LinkPort::flush()
{
    // As send(): called by a link layer, in the thread, the lock held.
    const Release released{m_manager->m_mutex};
    return m_link->flush();
}

TransportCounters DatalinkManager::LinkPort::counters() const
{
    return m_link->counters();
}

void DatalinkManager::LinkPort::onFrame(Neighbour from, std::span<const std::uint8_t> frame)
{
    m_manager->receive(m_index, from, frame);
}

void DatalinkManager::LinkPort::onReceiveDue()
{
    m_manager->wakeUp();
}

AbsLink &DatalinkManager::LinkPort::link() const
{
    return *m_link;
}

// ---------------------------------------------------------------------------------------------
// DatalinkManager

DatalinkManager::DatalinkManager(time::Clocks clocks,
                                 time::TimeManager &time,
                                 diag::DiagManager &diag,
                                 act::ao::AbsActiveObject<DatalinkWakeUp> &thread,
                                 std::span<const LinkConfig> links,
                                 NodeIdentity self,
                                 DatalinkStorage storage)
    : m_clocks(clocks),
      m_time(time),
      m_thread(thread),
      m_self(self),
      m_logger(diag.createLogger("datalink")),
      m_linkCount(areValid(links, storage) ? links.size() : 0),
      m_nodeLayer(
          self, std::span<LinkLayer *const>(m_layerPointers.data(), m_linkCount), storage.nodes),
      m_received(storage.received),
      m_outgoing(storage.outgoing),
      m_tick(clocks.system, [this](act::timer::Timer::StartId /*start*/) { wakeUp(); })
{
    // The node layer keeps the span of the pointers only: they are set before it is started.
    for (std::size_t i = 0; i < m_linkCount; ++i)
    {
        const auto index = static_cast<std::uint8_t>(i);
        m_configs.at(i) = links[i];
        m_ports.at(i).bind(*this, *links[i].link, index);
        m_layerPointers.at(i) = &m_linkLayers.at(i).emplace(index,
                                                            m_ports.at(i),
                                                            links[i].timing,
                                                            links[i].window,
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
                         << " links, of consistent times, of a window of 1 to " << MAX_WINDOW
                         << ", each with a place for a neighbour";
        return false;
    }
    const auto stopLinks = [this](std::size_t count) {
        for (std::size_t i = 0; i < count; ++i)
        {
            m_ports.at(i).link().stop();
        }
    };
    // The object starts once init() returns: a block a link gives before is queued for it.
    for (std::size_t i = 0; i < m_linkCount; ++i)
    {
        const AbsLink::StartResult linkStarted = m_ports.at(i).link().start(m_ports.at(i));
        if (linkStarted != AbsLink::StartResult::OK)
        {
            stopLinks(i);
            m_logger.error() << "link " << i
                             << " did not start: " << static_cast<unsigned>(linkStarted);
            return false;
        }
    }
    m_tick.startPeriodic(TICK_PERIOD);
    // Held by the object until it starts: its first turn starts the layers, whose first beacons
    // go at once.
    wakeUp();
    return true;
}

void DatalinkManager::stop()
{
    m_tick.stop();
    // The object is stopped by the program afterwards: a turn asked before then gives its blocks
    // to links stopped, which refuse them.
    for (std::size_t i = 0; i < m_linkCount; ++i)
    {
        m_ports.at(i).link().stop();
    }
}

std::optional<act::os::Clock::duration> DatalinkManager::displayOffsetOf(NodeId node) const
{
    const std::lock_guard lock{m_mutex};
    const NodeEntry *entry = m_nodeLayer.nodes().find(node);
    return entry == nullptr ? std::nullopt : entry->displayOffset;
}

std::optional<NodeType> DatalinkManager::typeOf(NodeId node) const
{
    const std::lock_guard lock{m_mutex};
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
    const std::lock_guard lock{m_mutex};
    for (std::size_t i = 0; i < m_linkCount; ++i)
    {
        counters.transport.at(i).droppedOversize += m_oversize.at(i);
        counters.link.at(i) = m_layerPointers.at(i)->counters();
        counters.receivedQueueFull.at(i) = m_receivedQueueFull.at(i);
    }
    counters.node = m_nodeLayer.counters();
    counters.node.malformed += m_malformedPayloads;
    counters.notTaken = m_notTaken;
    return counters;
}

void DatalinkManager::handle(const DatalinkWakeUp & /*wakeUp*/)
{
    // Cleared first: a wake-up from now on is posted, and makes one more turn.
    m_wakeUpWaits.exchange(false, std::memory_order_acq_rel);
    // The lock released: a link gives its blocks to its port, which takes it to queue them.
    for (std::size_t i = 0; i < m_linkCount; ++i)
    {
        m_ports.at(i).link().receivePending();
    }
    introduceNodeWatches();

    const std::lock_guard lock{m_mutex};
    const SysTime now = m_clocks.system.now();
    if (!m_layersStarted)
    {
        startLayers(now);
    }
    const bool hasFrames = !m_received.isEmpty() || !m_outgoing.isEmpty();
    const bool blocksLeft = receiveBlocks(now);
    const bool messagesLeft = sendMessages(now);
    m_services.process(now);
    // After the blocks and the messages of the turn: they may bring a deadline earlier. The
    // times returned are not used: the tick wakes the thread at least every TICK_PERIOD. A turn
    // for a service alone leaves them to the tick: the bulk lane makes hundreds a second.
    if (hasFrames || now - m_layersProcessedAt >= TICK_PERIOD / 2)
    {
        m_layersProcessedAt = now;
        static_cast<void>(m_nodeLayer.process(now, m_time.displayOffset()));
        for (std::size_t i = 0; i < m_linkCount; ++i)
        {
            static_cast<void>(m_layerPointers.at(i)->process(now));
        }
    }
    // After every send of the turn: a link that holds blocks sends them now.
    for (std::size_t i = 0; i < m_linkCount; ++i)
    {
        m_layerPointers.at(i)->flush();
    }
    if (blocksLeft || messagesLeft)
    {
        wakeUp();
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
        const std::lock_guard lock{m_mutex};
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
    wakeUp();
    return SendResult::OK;
}

void DatalinkManager::receive(std::uint8_t link,
                              Neighbour from,
                              std::span<const std::uint8_t> block)
{
    FrameQueue::PushResult pushed = FrameQueue::PushResult::OK;
    {
        const std::lock_guard lock{m_mutex};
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
        wakeUp();
    }
}

void DatalinkManager::wakeUp()
{
    // One at most waits: the turn it makes takes all that is queued.
    if (m_wakeUpWaits.exchange(true, std::memory_order_acq_rel))
    {
        return;
    }
    if (!m_thread.postEvent(DatalinkWakeUp{}))
    {
        // Refused, and counted by the object: the next wake-up is posted, so that datalink does
        // not stall.
        m_wakeUpWaits.exchange(false, std::memory_order_acq_rel);
    }
}

void DatalinkManager::linkWatch(MessageWatch &watch)
{
    bool watched = false;
    {
        const std::lock_guard lock{m_mutex};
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
    const std::lock_guard lock{m_mutex};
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

void DatalinkManager::linkWatch(NodeWatch &watch)
{
    {
        const std::lock_guard lock{m_mutex};
        // Last: the watches are told in the order they were made.
        NodeWatch **link = &m_firstNodeWatch;
        while (*link != nullptr)
        {
            link = &(*link)->m_next;
        }
        *link = &watch;
    }
    // The thread tells it of the nodes already heard.
    wakeUp();
}

void DatalinkManager::unlinkWatch(NodeWatch &watch)
{
    const std::lock_guard lock{m_mutex};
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

DatalinkManager::LinkServiceResult DatalinkManager::linkService(ServiceLink &link)
{
    ServiceList::LinkResult linked = ServiceList::LinkResult::OK;
    {
        const std::lock_guard lock{m_mutex};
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
    const std::lock_guard lock{m_mutex};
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
            const std::lock_guard lock{m_mutex};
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

std::optional<Route> DatalinkManager::routeTowards(NodeType type) const
{
    std::optional<Route> route;
    m_nodeLayer.nodes().forEachHeard(type, [&route](const NodeEntry &entry) {
        if (!route.has_value())
        {
            route = entry.route;
        }
    });
    return route;
}

void DatalinkManager::callUnlocked(void *context, CallOut call)
{
    const Release released{m_mutex};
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
    const std::lock_guard lock{m_mutex};
    return isKnownLockHeld(node);
}

void DatalinkManager::forEachNodeOf(NodeType type, void *context, NodeVisitor visit) const
{
    const std::lock_guard lock{m_mutex};
    forEachNodeOfLockHeld(type, context, visit);
}

void DatalinkManager::runLocked(void *context, CallOut call)
{
    {
        const std::lock_guard lock{m_mutex};
        call(context);
    }
    wakeUp();
}

std::span<const LinkConfig> DatalinkManager::links() const
{
    return std::span{m_configs}.first(m_linkCount);
}

void DatalinkManager::wake()
{
    wakeUp();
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
}

void DatalinkManager::onAppeared(NodeId node, NodeType type)
{
    const bool restarted = m_restarting == node;
    m_restarting.reset();
    {
        const Release released{m_mutex};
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
        const Release released{m_mutex};
        m_logger.info() << "node lost: " << nodeTypeName(type) << ' ' << NodeIdText{node}.text();
    }
    notifyNodeWatches(type, node, false);
    m_services.tellLost(node, type);
}

void DatalinkManager::onForgotten(NodeId node)
{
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
    const Release released{m_mutex};
    m_logger.error() << "table full: node " << NodeIdText{ignored}.text() << " ignored";
}

void DatalinkManager::onIncompatible(std::uint8_t link, Neighbour neighbour, std::uint8_t version)
{
    // Told once per neighbour by its link layer, until it greets with the same version.
    const Release released{m_mutex};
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
        const Release released{m_mutex};
        delivered = call->deliver(call->owner, source, payload);
    }
    // Counted, not logged: anything that reaches a link could flood the logs.
    if (delivered == MessageWatch::DeliverResult::MALFORMED)
    {
        ++m_malformedPayloads;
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
        const Release released{m_mutex};
        notify(owner, node);
    }
}

} // namespace quadrille::datalink
