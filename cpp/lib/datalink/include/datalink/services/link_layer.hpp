#pragma once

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

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief The link layer of one link: knows its neighbours by a handshake, keeps them by a
 *        heartbeat, and carries the envelopes to them and from them, acknowledged or not
 *
 * The layer broadcasts a BEACON at start(), then every beaconPeriod, whether its neighbours are up
 * or not. A beacon is taken by its rules, in order: of another version, the neighbour is left
 * incompatible; with the start number of this node, it is its own, ignored; with the start number
 * of another place up or greeted, it is that node heard by a second address, ignored and counted
 * in secondAddress; from a neighbour up with the same start, it changes nothing and refreshes
 * nothing; from a neighbour up with another start, it is a restart, told down, then greeted; from a
 * neighbour not known, or down, it takes a place, its start kept, and is greeted. Greeted is sent a
 * HELLO; greeted again by a beacon of another start, or by one of the same start ackTimeout or more
 * after its last HELLO, as the HELLO or its answer may be lost. A place greeted that does not come
 * up within neighbourLostAfter of its last HELLO is freed, with nothing told.
 *
 * A neighbour is down until a HELLO or a HELLO_ACK of the same version comes from it; every HELLO
 * is answered by a HELLO_ACK. A greeting from a neighbour not up, whose start number another place
 * up holds, is ignored and counted in secondAddress. One whose start number another place only
 * greeted holds moves that place to its address, or frees it when the greeting has a place of its
 * own. A HELLO with another start number from a neighbour up is a restart, told down then up. A
 * greeting of another version leaves the neighbour incompatible.
 * Any other block from a neighbour down, or not known, is answered by a NACK; from a neighbour
 * greeted or incompatible, it is dropped: a NACK sent while greeted would reach the other side once
 * up, and put it down again. A NACK puts a neighbour up down, and greets it at once. A NACK from a
 * neighbour not up changes nothing: one HELLO for the NACK of a whole window. A KEEPALIVE goes to
 * a neighbour up that nothing was sent to for keepaliveAfter; a neighbour up silent for
 * neighbourLostAfter is down.
 *
 * A DATA takes the next 8-bit id of its neighbour and a place in the window, at most
 * the window of its link per neighbour, and only while its id is less than 64 ids past the
 * oldest DATA in flight to that neighbour: the ids in flight then stay inside the bitmap of the
 * receiver, and an id is never used twice while in flight. It is sent again every ackTimeout until
 * its ACK comes, retries times at most, then it fails: dropped and counted. It fails too when its
 * neighbour goes down or sends a HELLO, and is never sent again once its receiver may have
 * forgotten its ids. The receiver acknowledges every DATA at once, and gives up its envelope only
 * when its id is new: it keeps the highest id received and a bitmap of the 64 ids below it,
 * forgotten when the neighbour goes down or up, on a HELLO, and after neighbourLostAfter with no
 * DATA. Order is not kept: a DATA sent again comes after those sent behind it.
 * A DATA acknowledged after one send gives a round trip, from its send to its ACK, counted in
 * counters(): their count, sum, shortest and longest.
 *
 * Passive: it reads no clock, arms no timer and starts no thread; the time is given to each call.
 * Not reentrant: onBlock() and process() are never called from inside a call of this layer, from
 * its listener or from its link; a link hands its blocks to a queue, emptied between the calls.
 * Its listener may call send(), hasRoom(), isUp() and forEachUp(). It allocates nothing: its
 * places are given by the program.
 */
class LinkLayer
{
  public:
    /** @brief Why send() did not take an envelope */
    enum class SendResult : std::uint8_t
    {
        OK,          ///< The envelope is sent
        NOT_UP,      ///< The neighbour is not up: the envelope is dropped
        WINDOW_FULL, ///< Too many DATA in flight to the neighbour: the envelope is dropped
        TOO_LARGE    ///< The envelope is longer than MAX_ENVELOPE_SIZE: dropped
    };

    /** @brief The longest envelope, in bytes: a block less the header of a DATA */
    static constexpr std::size_t MAX_ENVELOPE_SIZE = BLOCK_SIZE - 2;

    /**
     * @brief The longest wait process() returns: what it returns when nothing else is due, as
     *        before start()
     */
    static constexpr time::Duration IDLE_WAIT = std::chrono::seconds(1);

    /**
     * @brief Makes a link layer over a link, with no neighbour known
     * @param index The index of the link in its node, given back to the listener
     * @param link The link it sends with; its blocks are given to onBlock() by the caller
     * @param timing The times of the link layer, consistent (LinkTiming::isConsistent())
     * @param window The most DATA in flight to one neighbour, 1 to MAX_WINDOW
     * @param ownStart The start number of this run of the node, different at each start
     * @param storage The places it works in, emptied here; at least one neighbour
     */
    LinkLayer(std::uint8_t index,
              AbsLink &link,
              LinkTiming timing,
              std::size_t window,
              std::uint32_t ownStart,
              LinkLayerStorage storage);

    /**
     * @brief Starts: broadcasts the first beacon
     * @note Blocks given before start() are dropped.
     * @param listener Told the envelopes and the neighbours, from the calls of this layer
     * @param now The time
     */
    void start(AbsLinkLayerListener &listener, time::TimePoint<time::SystemClock> now);

    /**
     * @brief Takes a block that the link received
     * @param from The neighbour it came from
     * @param block Its bytes, valid only during the call
     * @param now The time
     */
    void onBlock(Neighbour from,
                 std::span<const std::uint8_t> block,
                 time::TimePoint<time::SystemClock> now);

    /**
     * @brief Sends an envelope to a neighbour up: when ACKED, as a DATA kept in the window until
     *        acknowledged or failed; when NO_ACK, as a DATA_NO_ACK sent once
     * @param to The neighbour
     * @param delivery How to carry it
     * @param envelope The encoded envelope, at most MAX_ENVELOPE_SIZE bytes
     * @param now The time
     * @return OK when sent, else why it is dropped; WINDOW_FULL, counted in refusedWindowFull and
     *         using no id, when hasRoom() is false for a neighbour up
     */
    [[nodiscard]] SendResult send(Neighbour to,
                                  Delivery delivery,
                                  std::span<const std::uint8_t> envelope,
                                  time::TimePoint<time::SystemClock> now);

    /**
     * @brief Tell whether send() would take a DATA to a neighbour now
     * @param to The neighbour
     * @return True when it is up, fewer DATA than the window of the link are in flight to it,
     *         its next id is less than 64 ids past the oldest DATA in flight to it, and a place of
     *         the storage is free
     */
    [[nodiscard]] bool hasRoom(Neighbour to) const;

    /**
     * @brief Tell whether a neighbour is up
     * @param to The neighbour
     * @return True when the handshake with it is done and it is not lost
     */
    [[nodiscard]] bool isUp(Neighbour to) const;

    /**
     * @brief Calls a function with each neighbour up
     * @tparam TCallback A callable taking a Neighbour
     * @param callback Called once per neighbour up; it must not call this layer
     */
    template <class TCallback>
    void forEachUp(TCallback callback) const
    {
        for (const NeighbourEntry &entry : m_storage.neighbours)
        {
            if (entry.used && entry.state == NeighbourState::UP)
            {
                callback(entry.address);
            }
        }
    }

    /**
     * @brief Does what is due: the neighbours lost, the places greeted freed, the DATA sent again
     *        or failed, the KEEPALIVE, the beacon
     * @note onBlock() and send() can bring a deadline earlier than the last value returned: a
     *       DATA sent is due again after ackTimeout, a neighbour up needs its KEEPALIVE. The
     *       caller runs process() again after them.
     * @param now The time
     * @return The next time something is due, among them lastSent + ackTimeout of each DATA in
     *         flight and the next beacon; now + IDLE_WAIT at most
     */
    [[nodiscard]] time::TimePoint<time::SystemClock> process(
        time::TimePoint<time::SystemClock> now);

    /**
     * @brief Flush the link, and count the blocks it refused
     * @note Called by the caller of process(), after it, at the end of each turn.
     */
    void flush();

    /**
     * @brief Get what the layer dropped or refused
     * @return The counts since it was made
     */
    [[nodiscard]] LinkLayerCounters counters() const;

    /**
     * @brief Get the index of its link in its node
     * @return The index given at construction
     */
    [[nodiscard]] std::uint8_t index() const;

  private:
    /** @brief Takes a BEACON of the right size, by the rules of the class */
    void onBeacon(Neighbour from,
                  std::span<const std::uint8_t> block,
                  time::TimePoint<time::SystemClock> now);
    /** @brief Takes a HELLO or a HELLO_ACK of the right size */
    void onGreeting(Neighbour from,
                    LinkKind kind,
                    std::span<const std::uint8_t> block,
                    time::TimePoint<time::SystemClock> now);
    /** @brief Takes a NACK */
    void onNack(Neighbour from, time::TimePoint<time::SystemClock> now);
    /** @brief Takes a DATA, a DATA_NO_ACK, an ACK or a KEEPALIVE */
    void onFrame(Neighbour from,
                 LinkKind kind,
                 std::span<const std::uint8_t> block,
                 time::TimePoint<time::SystemClock> now);

    /**
     * @brief Takes an ACK: frees the DATA in flight it names, if any, and measures its round trip
     *        when it was sent once
     */
    void onAck(Neighbour from, std::uint8_t id, time::TimePoint<time::SystemClock> now);

    /** @brief Puts a neighbour up down: fails its DATA in flight, forgets its ids, and tells it */
    void goDown(NeighbourEntry &entry);
    /**
     * @brief Leaves a neighbour incompatible: down first if up, told once
     * @param version The version it speaks
     */
    void makeIncompatible(NeighbourEntry &entry, std::uint8_t version);
    /**
     * @brief Greets a neighbour not up: a HELLO, and the place kept as greeted
     * @param start The start number it is greeted at
     */
    void greet(NeighbourEntry &entry, std::uint32_t start, time::TimePoint<time::SystemClock> now);
    /** @brief Fails every DATA in flight to a neighbour, counted in failedAfterRetries */
    void failInFlight(Neighbour to);
    /**
     * @brief Sends again, or fails, the DATA in flight to a neighbour whose ACK is late
     * @param next Lowered to the earliest time one of them is due
     */
    void retry(Neighbour to,
               time::TimePoint<time::SystemClock> now,
               time::TimePoint<time::SystemClock> &next);
    /** @brief Broadcasts a beacon, and schedules the next one */
    void sendBeacon(time::TimePoint<time::SystemClock> now);
    /** @brief Sends a HELLO or a HELLO_ACK */
    void sendGreeting(Neighbour to, LinkKind kind, time::TimePoint<time::SystemClock> now);
    /** @brief Sends a block of a header and an optional body; refreshes lastSent of its entry */
    void sendBlock(Neighbour to,
                   std::span<const std::uint8_t> header,
                   std::span<const std::uint8_t> body,
                   time::TimePoint<time::SystemClock> now);

    /** @brief The entry of a neighbour, or nullptr */
    [[nodiscard]] NeighbourEntry *find(Neighbour address);
    /**
     * @brief The place up or greeted that holds a start number, at another address
     * @return The entry, or nullptr
     */
    [[nodiscard]] NeighbourEntry *holding(std::uint32_t start, Neighbour other);
    /** @brief The entry of a neighbour, or nullptr */
    [[nodiscard]] const NeighbourEntry *find(Neighbour address) const;
    /** @brief How many DATA are in flight to a neighbour */
    [[nodiscard]] std::size_t inFlightTo(Neighbour to) const;
    /**
     * @brief Tell whether a DATA to a neighbour would get a place in the window: few enough in
     *        flight to it, its next id close enough to the oldest of them, a place free
     */
    [[nodiscard]] bool windowHasRoom(const NeighbourEntry &entry) const;
    /** @brief A place of the storage for a DATA in flight, or nullptr */
    [[nodiscard]] InFlightFrame *freeInFlight();
    /**
     * @brief A place for a new neighbour: a free one, else the one neither up nor greeted heard the
     *        longest ago
     */
    [[nodiscard]] NeighbourEntry *place(Neighbour address, time::TimePoint<time::SystemClock> now);

    std::uint8_t m_index;
    AbsLink &m_link;
    LinkTiming m_timing;
    std::size_t m_window;
    std::uint32_t m_ownStart;
    LinkLayerStorage m_storage;
    AbsLinkLayerListener *m_listener{nullptr};
    time::TimePoint<time::SystemClock> m_nextBeacon; ///< When the next beacon is due
    LinkLayerCounters m_counters{};
};

} // namespace quadrille::datalink
