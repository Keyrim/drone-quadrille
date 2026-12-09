#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_record_slot.hpp"
#include "datalink/models/reliable_record_view.hpp"
#include "datalink/types/node_id.hpp"
#include "time/types/clocks.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief The sender of the reliable delivery towards one destination: numbers its records, and
 *        keeps each until the destination acknowledges it
 *
 * Built unbound, it gets its places with bind() and starts with open(), at a first number and with
 * an optional target node. A stream not opened is closed: it keeps nothing and offers nothing.
 *
 * The record numbered n is kept in the place n modulo the number of places, from the oldest
 * record held to the newest: a push fails while the oldest record held is as many numbers behind
 * as there are places, even if records after it are acknowledged.
 *
 * A record is due when it was never sent, when it was sent RELIABLE_RETRY ago or more, and every
 * record held when the backend appears. The due records are offered oldest first, only while the
 * backend is heard, until the caller has no more room.
 *
 * Only the records numbered below the oldest held plus RELIABLE_WINDOW are offered: the backend
 * has taken every record before the oldest held, and drops a record RELIABLE_WINDOW or more past
 * the last it took in order (ReliableReceiveStreams, TOO_FAR). The records past it wait, as with no
 * room, until an acknowledgement frees the oldest.
 *
 * Passive: it reads no clock and sends nothing itself; the time and the sending are given to
 * process(). Not reentrant. It allocates nothing: its places are given by the program.
 */
class ReliableStream
{
  public:
    /** @brief Why push() did not take a record */
    enum class PushResult : std::uint8_t
    {
        OK,       ///< The record is kept until the backend acknowledges it
        FULL,     ///< No place: the record is dropped, and counted in refusedFull
        TOO_LARGE ///< The payload is longer than RELIABLE_PAYLOAD_SIZE: dropped
    };

    /** @brief Makes a stream with no places, closed: bind() and open() make it work */
    ReliableStream() = default;

    /**
     * @brief Makes a sender with no record, bound, open with no target and numbered from 1
     * @param messageId The id of the message it sends
     * @param ownStart The start number of this run of the node, different at each start
     * @param slots The places of the records, emptied here; their number bounds the records held
     */
    ReliableStream(std::uint32_t messageId,
                   std::uint32_t ownStart,
                   std::span<ReliableRecordSlot> slots);

    /**
     * @brief Gives the stream its message, its run and its places; closes it
     * @param messageId The id of the message it sends
     * @param ownStart The start number of this run of the node, different at each start
     * @param slots The places of the records, emptied here; their number bounds the records held
     */
    void bind(std::uint32_t messageId, std::uint32_t ownStart, std::span<ReliableRecordSlot> slots);

    /**
     * @brief Opens the stream, with no record, numbering from a number
     * @param target The node it sends to, if any
     * @param firstNumber The number of the first record pushed; it is also the oldest held until a
     *        record is acknowledged, so the receiver sees nothing below it outstanding
     */
    void open(std::optional<NodeId> target, std::uint32_t firstNumber);

    /**
     * @brief Tells whether the stream is open
     * @return False until open(), and after close()
     */
    [[nodiscard]] bool isOpen() const;

    /**
     * @brief Get the node the stream sends to
     * @return The target given to open() or retarget(), if any
     */
    [[nodiscard]] std::optional<NodeId> target() const;

    /**
     * @brief Changes the target, keeping every record; each is due at once
     * @param target The new target, if any
     */
    void retarget(std::optional<NodeId> target);

    /**
     * @brief Frees every record and closes the stream
     * @return How many records it held
     */
    [[nodiscard]] std::uint32_t close();

    /**
     * @brief Get the number the next record pushed gets
     * @return The number to give to open() to go on after close()
     */
    [[nodiscard]] std::uint32_t nextNumber() const;

    /**
     * @brief Keeps a record, numbered after the last one, due at once
     * @param payload The encoded message, at most RELIABLE_PAYLOAD_SIZE bytes; copied
     * @return OK when kept, else why it is dropped; FULL when the stream is closed
     */
    [[nodiscard]] PushResult push(std::span<const std::uint8_t> payload);

    /**
     * @brief Offers the due records, oldest first, until one is refused or the window is reached
     * @note A record numbered the oldest held plus RELIABLE_WINDOW or more is not offered: it would
     *       be dropped as too far by the backend. It waits, and nothing is counted.
     * @tparam TTrySend A callable taking a `const ReliableRecordView &` and returning true when it
     *         sent the record, false when there is no room for it
     * @param now The time
     * @param targetHeard Whether the target is heard; nothing is offered while it is not
     * @param trySend Called once per record offered; a record it refuses is the first offered on
     *        the next call, and nothing is counted. It must not call this stream.
     */
    template <class TTrySend>
    void process(time::TimePoint<time::SystemClock> now, bool targetHeard, TTrySend trySend)
    {
        if (!m_open || !targetHeard)
        {
            return;
        }
        for (std::uint32_t number = m_oldest; number != m_next; ++number)
        {
            if (number - m_oldest >= RELIABLE_WINDOW)
            {
                return;
            }
            ReliableRecordSlot &slot = slotOf(number);
            if (!slot.used || (slot.sent && now - slot.lastSent < RELIABLE_RETRY))
            {
                continue;
            }
            const ReliableRecordView record{
                .senderStart = m_ownStart,
                .number = number,
                .oldestHeld = m_oldest,
                .messageId = m_messageId,
                .payload = std::span<const std::uint8_t>(slot.payload).first(slot.size),
            };
            if (!trySend(record))
            {
                return;
            }
            slot.sent = true;
            slot.lastSent = now;
        }
    }

    /**
     * @brief Frees the records an acknowledgement of the backend covers
     * @param senderStart The start number the acknowledgement is for; another than the own start
     *        frees nothing
     * @param upTo Every record up to this number is freed
     * @param above Bit i set: the record upTo + 1 + i is freed
     */
    void onAck(std::uint32_t senderStart, std::uint32_t upTo, std::uint64_t above);

    /** @brief Makes every record held due at once: the backend appeared, or appeared again */
    void onTargetAppeared();

    /**
     * @brief Get the id of the message it sends
     * @return The id given at construction
     */
    [[nodiscard]] std::uint32_t messageId() const;

    /**
     * @brief Get what the stream refused
     * @return The counts since it was made; only refusedFull is used
     */
    [[nodiscard]] ReliableCounters counters() const;

  private:
    /** @brief The place of a record number */
    [[nodiscard]] ReliableRecordSlot &slotOf(std::uint32_t number);
    /** @brief Frees a record held, if it is */
    void release(std::uint32_t number);

    std::uint32_t m_messageId{0};
    std::uint32_t m_ownStart{0};
    std::span<ReliableRecordSlot> m_slots;
    bool m_open{false};
    std::optional<NodeId> m_target;
    std::uint32_t m_oldest{1}; ///< The oldest number held; m_next when none is
    std::uint32_t m_next{1};   ///< The number of the next record pushed
    ReliableCounters m_counters{};
};

} // namespace quadrille::datalink
