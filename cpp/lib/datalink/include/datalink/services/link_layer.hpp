#pragma once

#include "datalink/constants/datalink_constants.hpp"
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
#include <optional>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief The link layer of one link: knows its neighbours by a handshake, keeps them by a
 *        heartbeat, and carries the envelopes to them and from them
 *
 * A neighbour is down until a HELLO or a HELLO_ACK of the same version comes from it. While the
 * fixed neighbour of the link, if any, is not up, a HELLO goes to it every helloPeriod; every
 * HELLO is answered by a HELLO_ACK. A HELLO with another start number from a neighbour up is a
 * restart, told down then up. A greeting of another version leaves the neighbour incompatible.
 * Any other block from a neighbour not up is answered by a NACK; a NACK puts the neighbour down,
 * and a HELLO goes to the fixed neighbour at once. A KEEPALIVE goes to a neighbour up that nothing
 * was sent to for keepaliveAfter; a neighbour up silent for neighbourLostAfter is down.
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
     * @brief The wait process() returns when nothing is due: with no neighbour up and no fixed
     *        neighbour, the layer has nothing to do until a block comes, which wakes its caller
     */
    static constexpr time::Duration IDLE_WAIT = std::chrono::seconds(1);

    /**
     * @brief Makes a link layer over a link, with no neighbour known
     * @param index The index of the link in its node, given back to the listener
     * @param link The link it sends with; its blocks are given to onBlock() by the caller
     * @param timing The times of the link layer, consistent (LinkTiming::isConsistent())
     * @param ownStart The start number of this run of the node, different at each start
     * @param storage The places it works in, emptied here; at least one neighbour
     */
    LinkLayer(std::uint8_t index,
              AbsLink &link,
              LinkTiming timing,
              std::uint32_t ownStart,
              LinkLayerStorage storage);

    /**
     * @brief Starts: sends the first HELLO to the fixed neighbour of the link, if it has one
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
     * @brief Sends an envelope to a neighbour up, as a DATA when ACKED, as a DATA_NO_ACK when
     *        NO_ACK
     * @param to The neighbour
     * @param delivery How to carry it
     * @param envelope The encoded envelope, at most MAX_ENVELOPE_SIZE bytes
     * @param now The time
     * @return OK when sent, else why it is dropped
     */
    [[nodiscard]] SendResult send(Neighbour to,
                                  Delivery delivery,
                                  std::span<const std::uint8_t> envelope,
                                  time::TimePoint<time::SystemClock> now);

    /**
     * @brief Tell whether send() would take a DATA to a neighbour now
     * @param to The neighbour
     * @return True when it is up and its window has room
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
     * @brief Does what is due: the HELLO, the KEEPALIVE, the neighbours lost
     * @param now The time
     * @return The next time something is due; now + IDLE_WAIT when nothing is
     */
    [[nodiscard]] time::TimePoint<time::SystemClock> process(
        time::TimePoint<time::SystemClock> now);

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
    /** @brief Takes a HELLO or a HELLO_ACK */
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

    /** @brief Puts a neighbour up down, and tells it; the HELLO start again to the fixed one */
    void goDown(NeighbourEntry &entry, time::TimePoint<time::SystemClock> now);
    /** @brief Sends a HELLO to the fixed neighbour, and schedules the next one */
    void sendHello(Neighbour to, time::TimePoint<time::SystemClock> now);
    /** @brief Sends a HELLO or a HELLO_ACK */
    void sendGreeting(Neighbour to, LinkKind kind, time::TimePoint<time::SystemClock> now);
    /** @brief Sends a block of a header and an optional body; refreshes lastSent of its entry */
    void sendBlock(Neighbour to,
                   std::span<const std::uint8_t> header,
                   std::span<const std::uint8_t> body,
                   time::TimePoint<time::SystemClock> now);

    /** @brief The entry of a neighbour, or nullptr */
    [[nodiscard]] NeighbourEntry *find(Neighbour address);
    /** @brief The entry of a neighbour, or nullptr */
    [[nodiscard]] const NeighbourEntry *find(Neighbour address) const;
    /** @brief A place for a new neighbour: a free one, else the one not up heard the longest ago */
    [[nodiscard]] NeighbourEntry *place(Neighbour address, time::TimePoint<time::SystemClock> now);

    std::uint8_t m_index;
    AbsLink &m_link;
    LinkTiming m_timing;
    std::uint32_t m_ownStart;
    LinkLayerStorage m_storage;
    std::optional<Neighbour> m_fixedNeighbour;
    AbsLinkLayerListener *m_listener{nullptr};
    time::TimePoint<time::SystemClock> m_nextHello; ///< When the next HELLO is due, while down
    LinkLayerCounters m_counters{};
};

} // namespace quadrille::datalink
