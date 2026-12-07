#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/ground_counters.hpp"
#include "datalink/models/ground_record_slot.hpp"
#include "datalink/models/ground_record_view.hpp"
#include "time/types/clocks.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief The sender of the ground delivery for one message type: numbers its records from 1, and
 *        keeps each until the backend acknowledges it
 *
 * The record numbered n is kept in the place n modulo the number of places, from the oldest
 * record held to the newest: a push fails while the oldest record held is as many numbers behind
 * as there are places, even if records after it are acknowledged.
 *
 * A record is due when it was never sent, when it was sent GROUND_RETRY ago or more, and every
 * record held when the backend appears. The due records are offered oldest first, only while the
 * backend is heard, until the caller has no more room.
 *
 * Only the records numbered below the oldest held plus GROUND_WINDOW are offered: the backend
 * has taken every record before the oldest held, and drops a record GROUND_WINDOW or more past
 * the last it took in order (GroundReceiveStreams, TOO_FAR). The records past it wait, as with no
 * room, until an acknowledgement frees the oldest.
 *
 * Passive: it reads no clock and sends nothing itself; the time and the sending are given to
 * process(). Not reentrant. It allocates nothing: its places are given by the program.
 */
class GroundStream
{
  public:
    /** @brief Why push() did not take a record */
    enum class PushResult : std::uint8_t
    {
        OK,       ///< The record is kept until the backend acknowledges it
        FULL,     ///< No place: the record is dropped, and counted in refusedFull
        TOO_LARGE ///< The payload is longer than GROUND_PAYLOAD_SIZE: dropped
    };

    /**
     * @brief Makes a sender with no record
     * @param messageId The id of the message it sends
     * @param ownStart The start number of this run of the node, different at each start
     * @param slots The places of the records, emptied here; their number bounds the records held
     */
    GroundStream(std::uint32_t messageId,
                 std::uint32_t ownStart,
                 std::span<GroundRecordSlot> slots);

    /**
     * @brief Keeps a record, numbered after the last one, due at once
     * @param payload The encoded message, at most GROUND_PAYLOAD_SIZE bytes; copied
     * @return OK when kept, else why it is dropped
     */
    [[nodiscard]] PushResult push(std::span<const std::uint8_t> payload);

    /**
     * @brief Offers the due records, oldest first, until one is refused or the window is reached
     * @note A record numbered the oldest held plus GROUND_WINDOW or more is not offered: it would
     *       be dropped as too far by the backend. It waits, and nothing is counted.
     * @tparam TTrySend A callable taking a `const GroundRecordView &` and returning true when it
     *         sent the record, false when there is no room for it
     * @param now The time
     * @param backendHeard Whether the backend is heard; nothing is offered while it is not
     * @param trySend Called once per record offered; a record it refuses is the first offered on
     *        the next call, and nothing is counted. It must not call this stream.
     */
    template <class TTrySend>
    void process(time::TimePoint<time::SystemClock> now, bool backendHeard, TTrySend trySend)
    {
        if (!backendHeard)
        {
            return;
        }
        for (std::uint32_t number = m_oldest; number != m_next; ++number)
        {
            if (number - m_oldest >= GROUND_WINDOW)
            {
                return;
            }
            GroundRecordSlot &slot = slotOf(number);
            if (!slot.used || (slot.sent && now - slot.lastSent < GROUND_RETRY))
            {
                continue;
            }
            const GroundRecordView record{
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
    void onBackendAppeared();

    /**
     * @brief Get the id of the message it sends
     * @return The id given at construction
     */
    [[nodiscard]] std::uint32_t messageId() const;

    /**
     * @brief Get what the stream refused
     * @return The counts since it was made; only refusedFull is used
     */
    [[nodiscard]] GroundCounters counters() const;

  private:
    /** @brief The place of a record number */
    [[nodiscard]] GroundRecordSlot &slotOf(std::uint32_t number);
    /** @brief Frees a record held, if it is */
    void release(std::uint32_t number);

    std::uint32_t m_messageId;
    std::uint32_t m_ownStart;
    std::span<GroundRecordSlot> m_slots;
    std::uint32_t m_oldest{1}; ///< The oldest number held; m_next when none is
    std::uint32_t m_next{1};   ///< The number of the next record pushed
    GroundCounters m_counters{};
};

} // namespace quadrille::datalink
