#include "datalink/services/bulk_lane.hpp"

#include "act_os/clock.hpp"
#include "datalink/constants/bulk_constants.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/bulk_ack.hpp"
#include "datalink/models/bulk_buffers.hpp"
#include "datalink/models/bulk_counters.hpp"
#include "datalink/models/bulk_header.hpp"
#include "datalink/models/bulk_slot.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/service_claim.hpp"
#include "datalink/services/abs_bulk_link.hpp"
#include "datalink/services/abs_datalink_service_port.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/bulk_receive_stream.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/utilities/bulk_codec.hpp"
#include "datalink/utilities/crc32.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <mutex>
#include <optional>
#include <span>
#include <utility>

namespace quadrille::datalink
{

// Blocks of a start with consecutive numbers fill a lane without leaving its window; after a loss,
// forward() holds back those past it.
static_assert(MAX_BULK_SLOTS <= BULK_WINDOW,
              "a lane full of consecutive blocks of a start must stay in its window");

namespace
{
    constexpr std::uint32_t SEQUENCE_MASK = (1U << BULK_SEQUENCE_BITS) - 1U;
    /** @brief One block in as many asks for its acknowledgement, of those a lane holds: the
     *         acknowledgements come well before the lane is full, and stay few */
    constexpr std::size_t ACKS_PER_LANE = 4;
    /** @brief The room told is low below this part of the lane, and told again once it is above
     *         twice it */
    constexpr std::size_t LOW_ROOM_PART = 8;
    /** @brief The part of the lane a relay keeps free by letting go of blocks sent */
    constexpr std::size_t SPARE_PART = 4;

    /** @brief Tell whether a number that goes round comes before another */
    bool isBefore(std::uint32_t one, std::uint32_t other)
    {
        return static_cast<std::int32_t>(one - other) < 0;
    }

    /** @brief The header of a slot */
    std::span<std::uint8_t, BULK_HEADER_SIZE> headerOf(BulkSlot &slot)
    {
        return std::span{slot.block}.first<BULK_HEADER_SIZE>();
    }

    /** @brief The bytes of a header after its flags and its size: the origin and the start, that
     *         every block of a start shares */
    constexpr std::size_t START_KEY_AT = 4;
    constexpr std::size_t START_KEY_SIZE = 12;
} // namespace

BulkLane::BulkLane(DatalinkManager &manager, BulkStorage storage)
    : m_manager(manager),
      m_port(manager),
      m_self(manager.self()),
      m_slots(storage.slots.first(std::min(storage.slots.size(), MAX_BULK_SLOTS))),
      m_receives(storage.receives),
      m_serviceLink{.service = this,
                    .claim = {.kind = ServiceKind::BULK_LANE, .messageId = 0},
                    .next = nullptr},
      m_room(m_slots.size())
{
    // A second lane of the manager is refused, logged by it, and listens to nothing.
    if (m_manager.linkService(m_serviceLink) != DatalinkManager::LinkServiceResult::OK)
    {
        return;
    }
    m_isLinked = true;
    for (std::size_t i = 0; i < m_ears.size(); ++i)
    {
        m_ears.at(i).bind(*this, static_cast<std::uint8_t>(i));
        if (AbsBulkLink *const link = bulkOf(i))
        {
            link->setBulkListener(&m_ears.at(i));
        }
    }
}

BulkLane::~BulkLane()
{
    for (std::size_t i = 0; m_isLinked && i < m_ears.size(); ++i)
    {
        if (AbsBulkLink *const link = bulkOf(i))
        {
            link->setBulkListener(nullptr);
        }
    }
    m_manager.unlinkService(m_serviceLink);
}

std::span<std::uint8_t> BulkLane::open()
{
    if (m_open == nullptr)
    {
        m_open = takeFreeSlot();
    }
    return m_open == nullptr ? std::span<std::uint8_t>{}
                             : std::span{m_open->block}.subspan<BULK_HEADER_SIZE>();
}

void BulkLane::seal(std::size_t size)
{
    BulkSlot *const slot = m_open;
    if (slot == nullptr)
    {
        return;
    }
    m_open = nullptr;
    if (size == 0)
    {
        slot->state.store(BulkSlotState::FREE, std::memory_order_release);
        return;
    }
    slot->isLocal = true;
    slot->size = BULK_HEADER_SIZE + std::min(size, BULK_PAYLOAD_SIZE);
    handOver(*slot);
}

BulkCounters BulkLane::counters() const
{
    return {.sent = m_counts.sent.load(std::memory_order_relaxed),
            .resent = m_counts.resent.load(std::memory_order_relaxed),
            .received = m_counts.received.load(std::memory_order_relaxed),
            .duplicates = m_counts.duplicates.load(std::memory_order_relaxed),
            .droppedCrc = m_counts.droppedCrc.load(std::memory_order_relaxed),
            .noPlace = m_counts.noPlace.load(std::memory_order_relaxed),
            .letGo = m_counts.letGo.load(std::memory_order_relaxed),
            .missing = m_counts.missing.load(std::memory_order_relaxed)};
}

std::size_t BulkLane::held() const
{
    return m_slots.size() - countIn(BulkSlotState::FREE);
}

std::size_t BulkLane::capacity() const
{
    return m_slots.size();
}

bool BulkLane::onMessage(NodeId /*source*/,
                         std::uint32_t /*messageId*/,
                         std::span<const std::uint8_t> /*payload*/,
                         act::os::Clock::time_point /*now*/)
{
    return false;
}

void BulkLane::onNodeAppeared(NodeId /*node*/, NodeType /*type*/)
{
}

void BulkLane::onNodeLost(NodeId /*node*/, NodeType /*type*/)
{
}

void BulkLane::onNodeForgotten(NodeId /*node*/)
{
}

void BulkLane::process(act::os::Clock::time_point now)
{
    if (!m_touched.exchange(false, std::memory_order_acq_rel) && !m_hasWorkLeft)
    {
        return;
    }
    m_now = now;
    m_route =
        m_self.type == NodeType::BACKEND ? std::nullopt : m_port.routeTowards(NodeType::BACKEND);
    m_port.callUnlocked(this, [](void *lane) { static_cast<BulkLane *>(lane)->work(); });
}

void BulkLane::Ear::bind(BulkLane &lane, std::uint8_t link)
{
    m_lane = &lane;
    m_link = link;
}

std::span<std::uint8_t> BulkLane::Ear::onBulkHeader(Neighbour from,
                                                    std::span<const std::uint8_t> header)
{
    BulkSlot *slot = nullptr;
    if (m_lane->isTaking())
    {
        // The slot of a payload that never came is used again.
        slot = m_filling != nullptr ? m_filling : m_lane->takeFreeSlot();
    }
    m_filling = nullptr;
    if (slot == nullptr)
    {
        m_lane->m_counts.noPlace.fetch_add(1, std::memory_order_relaxed);
        m_lane->m_refused.at(m_link).store(true, std::memory_order_release);
        m_lane->wake();
        return {};
    }
    const std::optional<BulkHeader> read = codec::decodeBulkHeader(header);
    if (!read.has_value())
    {
        slot->state.store(BulkSlotState::FREE, std::memory_order_release);
        return {};
    }
    std::ranges::copy(header.first<BULK_HEADER_SIZE>(), slot->block.begin());
    slot->isLocal = false;
    slot->link = m_link;
    slot->from = from;
    slot->size = BULK_HEADER_SIZE + read->size;
    m_filling = slot;
    return std::span{slot->block}.subspan(BULK_HEADER_SIZE, read->size);
}

void BulkLane::Ear::onBulkPayload()
{
    if (m_filling == nullptr)
    {
        return;
    }
    BulkSlot &slot = *m_filling;
    m_filling = nullptr;
    m_lane->handOver(slot);
}

void BulkLane::Ear::onBulkAck(Neighbour /*from*/, std::span<const std::uint8_t> ack)
{
    const std::optional<BulkAck> read = codec::decodeBulkAck(ack);
    if (!read.has_value())
    {
        return;
    }
    {
        const std::lock_guard guard{m_lane->m_acksGuard};
        if (m_lane->m_ackCount == m_lane->m_acks.size())
        {
            return;
        }
        m_lane->m_acks.at(m_lane->m_ackCount) = *read;
        ++m_lane->m_ackCount;
    }
    m_lane->wake();
}

bool BulkLane::isTaking() const
{
    return m_self.type != NodeType::BACKEND || m_deliver.load(std::memory_order_acquire) != nullptr;
}

AbsBulkLink *BulkLane::bulkOf(std::size_t link) const
{
    const std::span<const LinkConfig> links = m_port.links();
    return link < links.size() ? links[link].bulk : nullptr;
}

BulkSlot *BulkLane::takeFreeSlot()
{
    for (BulkSlot &slot : m_slots)
    {
        BulkSlotState expected = BulkSlotState::FREE;
        if (slot.state.compare_exchange_strong(expected,
                                               BulkSlotState::FILLING,
                                               std::memory_order_acq_rel))
        {
            return &slot;
        }
    }
    return nullptr;
}

void BulkLane::handOver(BulkSlot &slot)
{
    slot.ticket = m_nextTicket.fetch_add(1, std::memory_order_relaxed);
    slot.state.store(BulkSlotState::READY, std::memory_order_release);
    wake();
}

void BulkLane::wake()
{
    m_touched.store(true, std::memory_order_release);
    m_port.wake();
}

void BulkLane::work()
{
    takeAcks();
    takeReady();
    letGo();
    sendAcks();
    if (m_self.type != NodeType::BACKEND)
    {
        forward();
    }
    // A block to send again, or an acknowledgement to send, comes due by the time alone.
    m_hasWorkLeft = firstIn(BulkSlotState::SENT) != nullptr ||
                    firstIn(BulkSlotState::PENDING) != nullptr ||
                    std::ranges::any_of(m_receives, [](const BulkReceiveStream &stream) {
                        return stream.used && (stream.ackDue || stream.unacked != 0);
                    });
}

void BulkLane::takeAcks()
{
    std::array<BulkAck, MAX_WAITING_ACKS> acks{};
    std::size_t count = 0;
    {
        const std::lock_guard guard{m_acksGuard};
        count = m_ackCount;
        std::ranges::copy(std::span{m_acks}.first(count), acks.begin());
        m_ackCount = 0;
    }
    if (count != 0)
    {
        m_ackedAt = m_now;
    }
    for (const BulkAck &ack : std::span{acks}.first(count))
    {
        apply(ack);
    }
}

void BulkLane::apply(const BulkAck &ack)
{
    m_room = ack.room;
    std::optional<std::uint32_t> lastAcked; // by the order they were sent in
    const auto isOfTheAck = [&ack](BulkSlot &slot) {
        const BulkSlotState state = slot.state.load(std::memory_order_acquire);
        if (state != BulkSlotState::SENT && state != BulkSlotState::PENDING)
        {
            return false;
        }
        const std::optional<BulkHeader> header = codec::decodeBulkHeader(headerOf(slot));
        return header.has_value() && header->origin == ack.origin && header->start == ack.start;
    };
    for (BulkSlot &slot : m_slots)
    {
        if (!isOfTheAck(slot))
        {
            continue;
        }
        const std::int32_t ahead = codec::bulkDistance(slot.sequence, ack.next);
        const bool isAcked =
            ahead < 0 || (ahead > 0 && ahead <= std::numeric_limits<std::uint64_t>::digits &&
                          ((ack.above >> static_cast<unsigned>(ahead - 1)) & 1U) != 0U);
        if (!isAcked)
        {
            continue;
        }
        if (!lastAcked.has_value() || isBefore(*lastAcked, slot.sendNumber))
        {
            lastAcked = slot.sendNumber;
        }
        slot.state.store(BulkSlotState::FREE, std::memory_order_release);
    }
    if (!lastAcked.has_value())
    {
        return;
    }
    // A block sent well before one that came is lost: it goes again without waiting for its time.
    for (BulkSlot &slot : m_slots)
    {
        if (slot.state.load(std::memory_order_acquire) == BulkSlotState::SENT &&
            !isBefore(*lastAcked, slot.sendNumber + BULK_REORDER) && isOfTheAck(slot))
        {
            slot.state.store(BulkSlotState::PENDING, std::memory_order_release);
            m_counts.resent.fetch_add(1, std::memory_order_relaxed);
        }
    }
}

void BulkLane::takeReady()
{
    // As many at most as the lane holds: blocks that keep coming leave room for the rest.
    for (std::size_t taken = 0; taken < m_slots.size(); ++taken)
    {
        BulkSlot *const slot = firstIn(BulkSlotState::READY);
        if (slot == nullptr)
        {
            return;
        }
        if (slot->isLocal)
        {
            number(*slot);
            slot->state.store(BulkSlotState::PENDING, std::memory_order_release);
        }
        else
        {
            receive(*slot);
        }
    }
}

void BulkLane::number(BulkSlot &slot)
{
    slot.sequence = m_nextSequence;
    m_nextSequence = (m_nextSequence + 1U) & SEQUENCE_MASK;
    const std::span<const std::uint8_t> payload =
        std::span{slot.block}.first(slot.size).subspan(BULK_HEADER_SIZE);
    codec::encodeBulkHeader({.ackWanted = false,
                             .size = payload.size(),
                             .origin = m_self.id,
                             .start = m_self.start,
                             .sequence = slot.sequence,
                             .behind = 0,
                             .crc = checksum::crc32(payload)},
                            headerOf(slot));
}

void BulkLane::receive(BulkSlot &slot)
{
    const std::optional<BulkHeader> header = codec::decodeBulkHeader(headerOf(slot));
    const std::span<const std::uint8_t> payload =
        std::span{slot.block}.first(slot.size).subspan(BULK_HEADER_SIZE);
    const bool isIntact = header.has_value() && checksum::crc32(payload) == header->crc;
    if (isIntact)
    {
        take(*header, slot);
        return;
    }
    m_counts.droppedCrc.fetch_add(1, std::memory_order_relaxed);
    slot.state.store(BulkSlotState::FREE, std::memory_order_release);
}

void BulkLane::take(const BulkHeader &header, BulkSlot &slot)
{
    BulkReceiveStream *const stream = streamOf(header);
    if (stream == nullptr)
    {
        m_counts.noPlace.fetch_add(1, std::memory_order_relaxed);
        slot.state.store(BulkSlotState::FREE, std::memory_order_release);
        return;
    }
    stream->link = slot.link;
    stream->from = slot.from;
    const BulkReceiveStream::TakeResult taken = stream->take(header, m_now);
    const std::uint32_t missing = stream->takeMissing();
    m_counts.missing.fetch_add(missing, std::memory_order_relaxed);
    stream->untoldMissing += missing;
    if (taken != BulkReceiveStream::TakeResult::NEW)
    {
        // Its sender lost an acknowledgement, or goes past the window: it learns at once what
        // came.
        stream->ackDue = true;
        std::atomic<std::uint32_t> &dropped = taken == BulkReceiveStream::TakeResult::DUPLICATE
                                                  ? m_counts.duplicates
                                                  : m_counts.noPlace;
        dropped.fetch_add(1, std::memory_order_relaxed);
        slot.state.store(BulkSlotState::FREE, std::memory_order_release);
        return;
    }
    stream->ackDue = stream->ackDue || header.ackWanted;
    m_counts.received.fetch_add(1, std::memory_order_relaxed);
    if (m_self.type == NodeType::BACKEND)
    {
        deliver(header, std::exchange(stream->untoldMissing, 0), slot);
        slot.state.store(BulkSlotState::FREE, std::memory_order_release);
        return;
    }
    slot.sequence = header.sequence;
    slot.state.store(BulkSlotState::PENDING, std::memory_order_release);
}

void BulkLane::deliver(const BulkHeader &header, std::uint32_t missing, const BulkSlot &slot)
{
    // Never null: isTaking() lets no block in before deliverTo().
    const Deliver call = m_deliver.load(std::memory_order_acquire);
    call(m_owner,
         {.origin = header.origin,
          .start = header.start,
          .missing = missing,
          .payload = std::span{slot.block}.first(slot.size).subspan(BULK_HEADER_SIZE)});
}

void BulkLane::letGo()
{
    if (!m_ackedAt.has_value() || m_now - *m_ackedAt >= BULK_LATE_ACK)
    {
        return;
    }
    const std::size_t spare = m_slots.size() / SPARE_PART;
    for (std::size_t room = countIn(BulkSlotState::FREE); room < spare; ++room)
    {
        BulkSlot *oldest = nullptr;
        for (BulkSlot &slot : m_slots)
        {
            if (slot.state.load(std::memory_order_acquire) == BulkSlotState::SENT &&
                !slot.isLocal &&
                (oldest == nullptr || isBefore(slot.sendNumber, oldest->sendNumber)))
            {
                oldest = &slot;
            }
        }
        if (oldest == nullptr)
        {
            return;
        }
        oldest->state.store(BulkSlotState::FREE, std::memory_order_release);
        m_counts.letGo.fetch_add(1, std::memory_order_relaxed);
    }
}

BulkReceiveStream *BulkLane::streamOf(const BulkHeader &header)
{
    BulkReceiveStream *oldest = nullptr;
    for (BulkReceiveStream &stream : m_receives)
    {
        if (stream.isOf(header.origin, header.start))
        {
            return &stream;
        }
        if (oldest == nullptr ||
            (oldest->used && (!stream.used || stream.lastHeard < oldest->lastHeard)))
        {
            oldest = &stream;
        }
    }
    if (oldest != nullptr)
    {
        oldest->open(header.origin, header.start);
    }
    return oldest;
}

void BulkLane::sendAcks()
{
    const std::size_t room = countIn(BulkSlotState::FREE);
    std::array<bool, MAX_LINKS> refused{};
    for (std::size_t i = 0; i < refused.size(); ++i)
    {
        refused.at(i) = m_refused.at(i).exchange(false, std::memory_order_acq_rel);
    }
    const std::size_t lowRoom = m_slots.size() / LOW_ROOM_PART;
    for (BulkReceiveStream &stream : m_receives)
    {
        if (!stream.used)
        {
            continue;
        }
        const bool isLate = stream.unacked != 0 && m_now - stream.firstUnacked >= BULK_ACK_DELAY;
        const bool hasRoomAgain = stream.toldRoom <= lowRoom && room > 2 * lowRoom;
        AbsBulkLink *const link = bulkOf(stream.link);
        if (link == nullptr ||
            (!stream.ackDue && !isLate && !hasRoomAgain && !refused.at(stream.link)))
        {
            continue;
        }
        BulkAck ack = stream.ack();
        ack.room = static_cast<std::uint8_t>(
            std::min<std::size_t>(room, std::numeric_limits<std::uint8_t>::max()));
        std::array<std::uint8_t, BULK_ACK_SIZE> bytes{};
        codec::encodeBulkAck(ack, bytes);
        if (link->sendBulkAck(stream.from, bytes) == AbsLink::SendResult::OK)
        {
            stream.ackDue = false;
            stream.unacked = 0;
            stream.toldRoom = ack.room;
        }
    }
}

void BulkLane::forward()
{
    if (!m_route.has_value() || bulkOf(m_route->link) == nullptr)
    {
        // The blocks sent may never have come: they go again, to the next backend heard.
        sendAllAgain();
        return;
    }
    const act::os::Clock::duration retry = m_port.links()[m_route->link].timing.bulkRetry;
    if (m_sentBy != m_route)
    {
        sendAllAgain();
        m_sentBy = m_route;
        m_room = m_slots.size();
    }
    for (BulkSlot &slot : m_slots)
    {
        if (slot.state.load(std::memory_order_acquire) == BulkSlotState::SENT &&
            m_now - slot.sentAt >= retry)
        {
            slot.state.store(BulkSlotState::PENDING, std::memory_order_release);
            m_counts.resent.fetch_add(1, std::memory_order_relaxed);
        }
    }
    std::size_t inFlight = countIn(BulkSlotState::SENT);
    const std::size_t ackEvery = std::max<std::size_t>(m_slots.size() / ACKS_PER_LANE, 1);
    const BulkSlot *last = nullptr;    // the block looked at last
    std::uint32_t oldest = 0;          // the oldest number of its start
    const BulkSlot *waiting = nullptr; // the last block past the window of its start
    while (BulkSlot *const slot = firstIn(BulkSlotState::PENDING, waiting))
    {
        // No block is taken nor freed while they go: the oldest of a start does not change.
        if (last == nullptr || !IsSameStart(*last, *slot))
        {
            oldest = oldestOf(*slot);
        }
        last = slot;
        const auto behind = static_cast<std::uint32_t>(codec::bulkDistance(slot->sequence, oldest));
        if (behind >= BULK_WINDOW)
        {
            waiting = slot;
            continue;
        }
        // No room left in the next hop: one block alone goes now and then, in case the
        // acknowledgement that told of room was lost.
        const bool isProbe = inFlight == 0 && m_now - m_lastSend >= retry;
        if (inFlight >= m_room && !isProbe)
        {
            return;
        }
        const bool ackWanted = isProbe || m_sentSinceAckWanted + 1 >= ackEvery;
        if (!send(*slot, behind, ackWanted))
        {
            return; // no room in the link now: it goes at the next turn
        }
        m_sentSinceAckWanted = ackWanted ? 0 : m_sentSinceAckWanted + 1;
        ++inFlight;
    }
}

void BulkLane::sendAllAgain()
{
    for (BulkSlot &slot : m_slots)
    {
        if (slot.state.load(std::memory_order_acquire) == BulkSlotState::SENT)
        {
            slot.state.store(BulkSlotState::PENDING, std::memory_order_release);
            m_counts.resent.fetch_add(1, std::memory_order_relaxed);
        }
    }
}

std::uint32_t BulkLane::oldestOf(const BulkSlot &slot) const
{
    std::uint32_t oldest = slot.sequence;
    const auto keepOldest = [&oldest](std::uint32_t sequence) {
        if (codec::bulkDistance(sequence, oldest) < 0)
        {
            oldest = sequence;
        }
    };
    const std::optional<BulkHeader> header = codec::decodeBulkHeader(slot.block);
    for (const BulkReceiveStream &stream : m_receives)
    {
        if (header.has_value() && stream.isOf(header->origin, header->start))
        {
            keepOldest(stream.ack().next);
        }
    }
    for (const BulkSlot &other : m_slots)
    {
        const BulkSlotState state = other.state.load(std::memory_order_acquire);
        if ((state == BulkSlotState::SENT || state == BulkSlotState::PENDING) &&
            IsSameStart(slot, other))
        {
            keepOldest(other.sequence);
        }
    }
    return oldest;
}

bool BulkLane::send(BulkSlot &slot, std::uint32_t behind, bool ackWanted)
{
    if (!m_route.has_value())
    {
        return false;
    }
    const Route route = *m_route;
    AbsBulkLink *const link = bulkOf(route.link);
    if (link == nullptr)
    {
        return false;
    }
    std::optional<BulkHeader> header = codec::decodeBulkHeader(headerOf(slot));
    if (!header.has_value())
    {
        // Never: the header was checked when it came, or written here.
        slot.state.store(BulkSlotState::FREE, std::memory_order_release);
        return true;
    }
    static_assert(BULK_WINDOW <= std::numeric_limits<std::uint8_t>::max());
    header->ackWanted = ackWanted;
    header->behind = static_cast<std::uint8_t>(behind);
    codec::encodeBulkHeader(*header, headerOf(slot));
    if (link->sendBulk(route.neighbour, std::span{slot.block}.first(slot.size)) !=
        AbsLink::SendResult::OK)
    {
        return false;
    }
    slot.sendNumber = m_nextSendNumber++;
    slot.sentAt = m_now;
    slot.state.store(BulkSlotState::SENT, std::memory_order_release);
    m_lastSend = m_now;
    m_counts.sent.fetch_add(1, std::memory_order_relaxed);
    return true;
}

BulkSlot *BulkLane::firstIn(BulkSlotState state, const BulkSlot *after)
{
    // NOLINTNEXTLINE(misc-const-correctness): returned, for the caller to change it
    BulkSlot *first = nullptr;
    for (BulkSlot &slot : m_slots)
    {
        if (slot.state.load(std::memory_order_acquire) == state &&
            (after == nullptr || isBefore(after->ticket, slot.ticket)) &&
            (first == nullptr || isBefore(slot.ticket, first->ticket)))
        {
            first = &slot;
        }
    }
    return first;
}

std::size_t BulkLane::countIn(BulkSlotState state) const
{
    return static_cast<std::size_t>(std::ranges::count_if(m_slots, [state](const BulkSlot &slot) {
        return slot.state.load(std::memory_order_acquire) == state;
    }));
}

bool BulkLane::IsSameStart(const BulkSlot &one, const BulkSlot &other)
{
    return std::ranges::equal(std::span{one.block}.subspan<START_KEY_AT, START_KEY_SIZE>(),
                              std::span{other.block}.subspan<START_KEY_AT, START_KEY_SIZE>());
}

} // namespace quadrille::datalink
