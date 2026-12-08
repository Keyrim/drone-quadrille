#include "datalink/services/link_layer.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/in_flight_frame.hpp"
#include "datalink/models/link_layer_counters.hpp"
#include "datalink/models/link_layer_storage.hpp"
#include "datalink/models/link_timing.hpp"
#include "datalink/models/neighbour_entry.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_layer_listener.hpp"
#include "datalink/types/delivery.hpp"
#include "datalink/types/link_kind.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/neighbour_state.hpp"
#include "time/types/clocks.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <span>

namespace quadrille::datalink
{

namespace
{
    using SysTime = time::TimePoint<time::SystemClock>;

    /** @brief The size of a HELLO and of a HELLO_ACK: kind, version, start on 4 bytes */
    constexpr std::size_t GREETING_SIZE = 6;
    /** @brief The offset of the version in a greeting: 1, in every version of the protocol */
    constexpr std::size_t VERSION_OFFSET = 1;
    /** @brief The offset of the start number in a greeting */
    constexpr std::size_t START_OFFSET = 2;
    /** @brief The size of the start number in a greeting */
    constexpr std::size_t START_SIZE = 4;
    /** @brief The size of the header [kind][id] of a DATA, an ACK and a NACK */
    constexpr std::size_t ID_HEADER_SIZE = 2;
    /** @brief The size of the header [kind] of a DATA_NO_ACK and of a KEEPALIVE */
    constexpr std::size_t KIND_SIZE = 1;
    /** @brief The id of a NACK sent by a receiver that is not connected to the sender */
    constexpr std::uint8_t NOT_CONNECTED = 0;
    constexpr unsigned BYTE_SHIFT = 8;

    constexpr std::uint8_t byteOf(LinkKind kind)
    {
        return static_cast<std::uint8_t>(kind);
    }

    /** @brief An id ahead of the highest received by less than this is new; else it is behind */
    constexpr unsigned HALF_OF_THE_IDS = 128;
    /**
     * @brief How many ids below the highest received are told apart: the bits of seenBelow; the
     *        ids in flight to a neighbour span fewer than this, so a retry is always told apart
     */
    constexpr unsigned IDS_BELOW = 64;

    /** @brief Whether a DATA received is given up */
    enum class Arrival : std::uint8_t
    {
        NEW,      ///< Its id was not received: its envelope is given up
        DUPLICATE ///< Its id was received: it is only acknowledged
    };

    /** @brief Forgets the ids received from a neighbour: the next one is new */
    void forgetIds(NeighbourEntry &entry)
    {
        entry.idSeen = false;
        entry.highestId = 0;
        entry.seenBelow = 0;
    }

    /**
     * @brief Records the id of a DATA received from a neighbour, and tells whether it is new
     * @param forgetAfter The time with no DATA after which the ids received are forgotten
     */
    Arrival recordId(NeighbourEntry &entry,
                     std::uint8_t id,
                     SysTime now,
                     time::Duration forgetAfter)
    {
        if (entry.idSeen && now - entry.lastData >= forgetAfter)
        {
            forgetIds(entry);
        }
        entry.lastData = now;
        if (!entry.idSeen)
        {
            entry.idSeen = true;
            entry.highestId = id;
            entry.seenBelow = 0;
            return Arrival::NEW;
        }
        const auto ahead = static_cast<std::uint8_t>(id - entry.highestId);
        if (ahead == 0)
        {
            return Arrival::DUPLICATE;
        }
        if (ahead < HALF_OF_THE_IDS)
        {
            // The bitmap shifts by `ahead`; the former highest becomes the bit ahead - 1.
            entry.seenBelow = ahead >= IDS_BELOW ? 0 : entry.seenBelow << ahead;
            if (ahead <= IDS_BELOW)
            {
                entry.seenBelow |= std::uint64_t{1} << (ahead - 1U);
            }
            entry.highestId = id;
            return Arrival::NEW;
        }
        const auto behind = static_cast<std::uint8_t>(entry.highestId - id);
        if (behind > IDS_BELOW)
        {
            return Arrival::NEW; // too far behind to be told apart
        }
        const std::uint64_t bit = std::uint64_t{1} << (behind - 1U);
        if ((entry.seenBelow & bit) != 0)
        {
            return Arrival::DUPLICATE;
        }
        entry.seenBelow |= bit;
        return Arrival::NEW;
    }

    /** @brief Reads a start number, big-endian */
    std::uint32_t readStart(std::span<const std::uint8_t, START_SIZE> bytes)
    {
        std::uint32_t start = 0;
        for (const std::uint8_t byte : bytes)
        {
            start = (start << BYTE_SHIFT) | byte;
        }
        return start;
    }
} // namespace

LinkLayer::LinkLayer(std::uint8_t index,
                     AbsLink &link,
                     LinkTiming timing,
                     std::uint32_t ownStart,
                     LinkLayerStorage storage)
    : m_index(index),
      m_link(link),
      m_timing(timing),
      m_ownStart(ownStart),
      m_storage(storage),
      m_fixedNeighbour(link.fixedNeighbour())
{
    assert(timing.isConsistent());
    assert(!storage.neighbours.empty());
    std::ranges::fill(m_storage.neighbours, NeighbourEntry{});
    std::ranges::fill(m_storage.inFlight, InFlightFrame{});
}

void LinkLayer::start(AbsLinkLayerListener &listener, SysTime now)
{
    m_listener = &listener;
    if (m_fixedNeighbour.has_value())
    {
        sendHello(*m_fixedNeighbour, now);
    }
}

void LinkLayer::onBlock(Neighbour from, std::span<const std::uint8_t> block, SysTime now)
{
    if (m_listener == nullptr)
    {
        return;
    }
    if (block.empty())
    {
        ++m_counters.malformed;
        return;
    }
    const auto kind = static_cast<LinkKind>(block.front());
    switch (kind)
    {
        case LinkKind::HELLO:
        case LinkKind::HELLO_ACK:
            onGreeting(from, kind, block, now);
            return;
        case LinkKind::NACK:
            if (block.size() != ID_HEADER_SIZE)
            {
                ++m_counters.malformed;
                return;
            }
            onNack(from, now);
            return;
        case LinkKind::DATA:
        case LinkKind::DATA_NO_ACK:
        case LinkKind::ACK:
        case LinkKind::KEEPALIVE:
            onFrame(from, kind, block, now);
            return;
    }
    ++m_counters.malformed; // a kind this version does not know
}

void LinkLayer::onGreeting(Neighbour from,
                           LinkKind kind,
                           std::span<const std::uint8_t> block,
                           SysTime now)
{
    if (block.size() <= VERSION_OFFSET)
    {
        ++m_counters.malformed;
        return;
    }
    const std::uint8_t version = block[VERSION_OFFSET];
    if (version == PROTOCOL_VERSION && block.size() != GREETING_SIZE)
    {
        ++m_counters.malformed;
        return;
    }

    NeighbourEntry *entry = find(from);
    if (entry == nullptr)
    {
        entry = place(from, now);
        if (entry == nullptr)
        {
            ++m_counters.neighboursFull;
            return;
        }
    }
    if (kind == LinkKind::HELLO)
    {
        // Every HELLO is answered, of any version: the other side learns ours from the answer.
        sendGreeting(from, LinkKind::HELLO_ACK, now);
    }
    entry->lastHeard = now;
    if (kind == LinkKind::HELLO)
    {
        // A HELLO always means a new start of the neighbour.
        failInFlight(from);
        forgetIds(*entry);
    }

    if (version != PROTOCOL_VERSION)
    {
        if (entry->state == NeighbourState::UP)
        {
            goDown(*entry, now);
        }
        if (entry->state != NeighbourState::INCOMPATIBLE)
        {
            entry->state = NeighbourState::INCOMPATIBLE;
            ++m_counters.incompatible;
            m_listener->onIncompatible(m_index, from, version);
        }
        return;
    }

    const std::uint32_t start = readStart(block.subspan<START_OFFSET, START_SIZE>());
    const bool wasUp = entry->state == NeighbourState::UP;
    const bool restarted = wasUp && entry->start != start;
    entry->start = start;
    if (restarted)
    {
        goDown(*entry, now);
    }
    if (entry->state != NeighbourState::UP)
    {
        entry->state = NeighbourState::UP;
        entry->lastSent = now;
        forgetIds(*entry);
        m_listener->onNeighbourUp(m_index, from, now);
    }
}

void LinkLayer::onNack(Neighbour from, SysTime now)
{
    // A NACK does not refresh the neighbour: it says the other side does not know this one.
    // Whatever id it names, the neighbour goes down, which fails every DATA in flight to it.
    NeighbourEntry *entry = find(from);
    if (entry == nullptr || entry->state != NeighbourState::UP)
    {
        // Already down: the NACK of another frame of the same burst. The HELLO keep their
        // period, as each one makes the neighbour fail its own frames in flight.
        return;
    }
    m_counters.refusedNack += static_cast<std::uint32_t>(inFlightTo(from));
    goDown(*entry, now);
    if (m_fixedNeighbour == from)
    {
        sendHello(from, now);
    }
}

void LinkLayer::onFrame(Neighbour from,
                        LinkKind kind,
                        std::span<const std::uint8_t> block,
                        SysTime now)
{
    const bool sizeOk = (kind == LinkKind::DATA && block.size() >= ID_HEADER_SIZE) ||
                        (kind == LinkKind::ACK && block.size() == ID_HEADER_SIZE) ||
                        (kind == LinkKind::DATA_NO_ACK && block.size() >= KIND_SIZE) ||
                        (kind == LinkKind::KEEPALIVE && block.size() == KIND_SIZE);
    if (!sizeOk)
    {
        ++m_counters.malformed;
        return;
    }

    NeighbourEntry *entry = find(from);
    if (entry == nullptr || entry->state != NeighbourState::UP)
    {
        // An incompatible neighbour exchanges nothing but HELLO: it is not answered.
        if (entry == nullptr || entry->state != NeighbourState::INCOMPATIBLE)
        {
            const std::array<std::uint8_t, ID_HEADER_SIZE> nack{byteOf(LinkKind::NACK),
                                                                NOT_CONNECTED};
            sendBlock(from, nack, {}, now);
        }
        return;
    }
    entry->lastHeard = now;

    switch (kind)
    {
        case LinkKind::DATA:
        {
            const std::uint8_t id = block[1];
            const std::array<std::uint8_t, ID_HEADER_SIZE> ack{byteOf(LinkKind::ACK), id};
            sendBlock(from, ack, {}, now); // at once, duplicate or not
            if (recordId(*entry, id, now, m_timing.neighbourLostAfter) == Arrival::DUPLICATE)
            {
                ++m_counters.duplicates;
                return;
            }
            m_listener->onEnvelope(m_index,
                                   from,
                                   Delivery::ACKED,
                                   block.subspan(ID_HEADER_SIZE),
                                   now);
            return;
        }
        case LinkKind::DATA_NO_ACK:
            m_listener->onEnvelope(m_index, from, Delivery::NO_ACK, block.subspan(KIND_SIZE), now);
            return;
        case LinkKind::ACK:
            onAck(from, block[1]);
            return;
        default:
            return; // KEEPALIVE: refresh the neighbour only
    }
}

void LinkLayer::onAck(Neighbour from, std::uint8_t id)
{
    // An ACK of a DATA already acknowledged or failed names nothing: it is dropped.
    const auto acked =
        std::ranges::find_if(m_storage.inFlight, [from, id](const InFlightFrame &frame) {
            return frame.used && frame.to == from && frame.id == id;
        });
    if (acked != m_storage.inFlight.end())
    {
        acked->used = false;
    }
}

LinkLayer::SendResult LinkLayer::send(Neighbour to,
                                      Delivery delivery,
                                      std::span<const std::uint8_t> envelope,
                                      SysTime now)
{
    if (envelope.size() > MAX_ENVELOPE_SIZE)
    {
        return SendResult::TOO_LARGE;
    }
    NeighbourEntry *entry = find(to);
    if (entry == nullptr || entry->state != NeighbourState::UP)
    {
        return SendResult::NOT_UP;
    }
    if (delivery == Delivery::NO_ACK)
    {
        const std::array<std::uint8_t, KIND_SIZE> header{byteOf(LinkKind::DATA_NO_ACK)};
        sendBlock(to, header, envelope, now);
        return SendResult::OK;
    }
    if (!windowHasRoom(*entry))
    {
        ++m_counters.refusedWindowFull;
        return SendResult::WINDOW_FULL;
    }
    InFlightFrame *frame = freeInFlight();
    assert(frame != nullptr); // windowHasRoom() found one
    frame->used = true;
    frame->to = to;
    frame->id = entry->nextId;
    frame->sends = 1;
    frame->firstSent = now;
    frame->lastSent = now;
    frame->block[0] = byteOf(LinkKind::DATA);
    frame->block[1] = entry->nextId;
    std::ranges::copy(envelope, std::next(frame->block.begin(), ID_HEADER_SIZE));
    frame->size = ID_HEADER_SIZE + envelope.size();
    ++entry->nextId;
    sendBlock(to, std::span(frame->block).first(frame->size), {}, now);
    return SendResult::OK;
}

bool LinkLayer::hasRoom(Neighbour to) const
{
    const NeighbourEntry *entry = find(to);
    return entry != nullptr && entry->state == NeighbourState::UP && windowHasRoom(*entry);
}

bool LinkLayer::isUp(Neighbour to) const
{
    const NeighbourEntry *entry = find(to);
    return entry != nullptr && entry->state == NeighbourState::UP;
}

SysTime LinkLayer::process(SysTime now)
{
    if (m_listener == nullptr)
    {
        return now + IDLE_WAIT;
    }
    SysTime next = now + IDLE_WAIT;
    for (NeighbourEntry &entry : m_storage.neighbours)
    {
        if (!entry.used || entry.state != NeighbourState::UP)
        {
            continue;
        }
        if (now - entry.lastHeard >= m_timing.neighbourLostAfter)
        {
            goDown(entry, now);
            continue;
        }
        retry(entry.address, now, next);
        if (now - entry.lastSent >= m_timing.keepaliveAfter)
        {
            const std::array<std::uint8_t, KIND_SIZE> keepalive{byteOf(LinkKind::KEEPALIVE)};
            sendBlock(entry.address, keepalive, {}, now);
        }
        next = std::min({next,
                         entry.lastHeard + m_timing.neighbourLostAfter,
                         entry.lastSent + m_timing.keepaliveAfter});
    }
    if (m_fixedNeighbour.has_value() && !isUp(*m_fixedNeighbour))
    {
        if (now >= m_nextHello)
        {
            sendHello(*m_fixedNeighbour, now);
        }
        next = std::min(next, m_nextHello);
    }
    return next;
}

LinkLayerCounters LinkLayer::counters() const
{
    return m_counters;
}

std::uint8_t LinkLayer::index() const
{
    return m_index;
}

void LinkLayer::goDown(NeighbourEntry &entry, SysTime now)
{
    failInFlight(entry.address);
    forgetIds(entry);
    entry.state = NeighbourState::DOWN;
    if (m_fixedNeighbour == entry.address)
    {
        m_nextHello = now; // the HELLO start again at once
    }
    m_listener->onNeighbourDown(m_index, entry.address);
}

void LinkLayer::failInFlight(Neighbour to)
{
    for (InFlightFrame &frame : m_storage.inFlight)
    {
        if (frame.used && frame.to == to)
        {
            frame.used = false;
            ++m_counters.failedAfterRetries;
        }
    }
}

void LinkLayer::retry(Neighbour to, SysTime now, SysTime &next)
{
    for (InFlightFrame &frame : m_storage.inFlight)
    {
        if (!frame.used || frame.to != to)
        {
            continue;
        }
        if (now - frame.lastSent >= m_timing.ackTimeout)
        {
            // Never sent again once its receiver may have forgotten its id: it would be new there.
            if (frame.sends > m_timing.retries ||
                now - frame.firstSent >= m_timing.neighbourLostAfter)
            {
                frame.used = false;
                ++m_counters.failedAfterRetries;
                continue;
            }
            sendBlock(to, std::span(frame.block).first(frame.size), {}, now);
            ++frame.sends;
            frame.lastSent = now;
        }
        next = std::min(next, frame.lastSent + m_timing.ackTimeout);
    }
}

void LinkLayer::sendHello(Neighbour to, SysTime now)
{
    sendGreeting(to, LinkKind::HELLO, now);
    m_nextHello = now + m_timing.helloPeriod;
}

void LinkLayer::sendGreeting(Neighbour to, LinkKind kind, SysTime now)
{
    const std::array<std::uint8_t, GREETING_SIZE> greeting{
        byteOf(kind),
        PROTOCOL_VERSION,
        static_cast<std::uint8_t>(m_ownStart >> (3 * BYTE_SHIFT)),
        static_cast<std::uint8_t>(m_ownStart >> (2 * BYTE_SHIFT)),
        static_cast<std::uint8_t>(m_ownStart >> BYTE_SHIFT),
        static_cast<std::uint8_t>(m_ownStart),
    };
    sendBlock(to, greeting, {}, now);
}

void LinkLayer::sendBlock(Neighbour to,
                          std::span<const std::uint8_t> header,
                          std::span<const std::uint8_t> body,
                          SysTime now)
{
    std::array<std::uint8_t, BLOCK_SIZE> block{};
    assert(header.size() + body.size() <= block.size());
    std::ranges::copy(body, std::ranges::copy(header, block.begin()).out);
    // A block the transport refuses is as one it loses: the acknowledgement covers it, and a
    // transport counts what it drops itself.
    static_cast<void>(m_link.send(to, std::span(block).first(header.size() + body.size())));
    NeighbourEntry *entry = find(to);
    if (entry != nullptr)
    {
        entry->lastSent = now;
    }
}

NeighbourEntry *LinkLayer::find(Neighbour address)
{
    const auto found =
        std::ranges::find_if(m_storage.neighbours, [address](const NeighbourEntry &entry) {
            return entry.used && entry.address == address;
        });
    return found == m_storage.neighbours.end() ? nullptr : &*found;
}

const NeighbourEntry *LinkLayer::find(Neighbour address) const
{
    const auto found =
        std::ranges::find_if(m_storage.neighbours, [address](const NeighbourEntry &entry) {
            return entry.used && entry.address == address;
        });
    return found == m_storage.neighbours.end() ? nullptr : &*found;
}

std::size_t LinkLayer::inFlightTo(Neighbour to) const
{
    return static_cast<std::size_t>(
        std::ranges::count_if(m_storage.inFlight, [to](const InFlightFrame &frame) {
            return frame.used && frame.to == to;
        }));
}

bool LinkLayer::windowHasRoom(const NeighbourEntry &entry) const
{
    // The span from the oldest id in flight to the next id stays inside the bitmap of the
    // receiver: a retry is never taken there as new, nor a new DATA as a duplicate.
    std::size_t inFlight = 0;
    unsigned span = 0;
    for (const InFlightFrame &frame : m_storage.inFlight)
    {
        if (frame.used && frame.to == entry.address)
        {
            ++inFlight;
            span = std::max(span, unsigned{static_cast<std::uint8_t>(entry.nextId - frame.id)});
        }
    }
    return inFlight < MAX_IN_FLIGHT_PER_NEIGHBOUR && span < IDS_BELOW &&
           std::ranges::any_of(
               m_storage.inFlight,
               [](const InFlightFrame &frame) { return !frame.used; });
}

InFlightFrame *LinkLayer::freeInFlight()
{
    const auto found = std::ranges::find_if(m_storage.inFlight,
                                            [](const InFlightFrame &frame) { return !frame.used; });
    return found == m_storage.inFlight.end() ? nullptr : &*found;
}

NeighbourEntry *LinkLayer::place(Neighbour address, SysTime now)
{
    NeighbourEntry *chosen = nullptr;
    for (NeighbourEntry &entry : m_storage.neighbours)
    {
        if (!entry.used)
        {
            chosen = &entry;
            break;
        }
        // An incompatible neighbour is not up either: its place is taken as a down one.
        if (entry.state != NeighbourState::UP &&
            (chosen == nullptr || entry.lastHeard < chosen->lastHeard))
        {
            chosen = &entry;
        }
    }
    if (chosen != nullptr)
    {
        *chosen = NeighbourEntry{};
        chosen->used = true;
        chosen->address = address;
        chosen->lastHeard = now;
        chosen->lastSent = now;
    }
    return chosen;
}

} // namespace quadrille::datalink
