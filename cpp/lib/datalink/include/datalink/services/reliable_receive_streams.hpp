#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/models/reliable_record_view.hpp"
#include "datalink/types/node_id.hpp"

#include <act_os/clock.hpp>

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief The receiver of the reliable delivery: tells which records to deliver, in any order, and
 *        acknowledges those taken, for every sender and one message type, that of its receiver
 *
 * A stream is one start of a sender and one message type. It keeps the number up to which every
 * record is taken, and the window of the RELIABLE_WINDOW records that follow it (SequenceWindow); a
 * record further ahead is dropped, and comes again. A stream is never below the oldest record its
 * sender holds: a new one starts right below it, and an existing one moves up to it, never back. A
 * record of another start of the sender replaces the stream of its type.
 *
 * Passive: it reads no clock and sends nothing itself; the time and the sending are given to
 * process(). Not reentrant. It allocates nothing: its places are given by the program.
 */
class ReliableReceiveStreams
{
  public:
    /** @brief What to do with a record */
    enum class Accept : std::uint8_t
    {
        DELIVER,   ///< New: give it to the receiver, then markTaken() if it took it
        DUPLICATE, ///< Already taken: markDuplicate(), so it is acknowledged again
        TOO_FAR,   ///< Past the window of its stream: dropped, counted in droppedTooFar
        NO_PLACE   ///< A new stream, and no place for it: dropped, counted in receiversFull
    };

    /**
     * @brief Makes a receiver with no stream
     * @param states The places of the streams, emptied here
     */
    explicit ReliableReceiveStreams(std::span<ReliableReceiveState> states);

    /**
     * @brief Tells what to do with a record, and makes its stream if it has none
     *
     * The oldest number the sender holds moves the window of an existing stream forward, never
     * back: every record below it was freed by an ack, so the stream takes them as taken before
     * the record itself is judged.
     *
     * @param source The node that sent it
     * @param record The record
     * @return Whether to deliver it, or why not
     */
    [[nodiscard]] Accept accept(NodeId source, const ReliableRecordView &record);

    /**
     * @brief Marks a record delivered and taken: the ack of its stream is due
     * @param source The node that sent it
     * @param record The record, for which accept() returned DELIVER
     * @param now The time
     */
    void markTaken(NodeId source, const ReliableRecordView &record, act::os::Clock::time_point now);

    /**
     * @brief Marks a record received again: the ack of its stream is due again
     * @param source The node that sent it
     * @param record The record, for which accept() returned DUPLICATE
     * @param now The time
     */
    void markDuplicate(NodeId source,
                       const ReliableRecordView &record,
                       act::os::Clock::time_point now);

    /**
     * @brief Sends the acks due, at most one per stream every RELIABLE_ACK_PERIOD
     * @tparam TSendAck A callable taking the source, the sender start, the message id, upTo and
     *         above of a stream, bit i of the last set when the record upTo + 1 + i is taken:
     *         `(NodeId, std::uint32_t, std::uint32_t, std::uint32_t, std::uint64_t)`
     * @param now The time
     * @param sendAck Called once per stream whose ack is due and was not sent for
     *        RELIABLE_ACK_PERIOD; it must not call this receiver
     */
    template <class TSendAck>
    void process(act::os::Clock::time_point now, TSendAck sendAck)
    {
        for (ReliableReceiveState &state : m_states)
        {
            if (!state.used || !state.ackDue ||
                (state.lastAck.has_value() && now - *state.lastAck < RELIABLE_ACK_PERIOD))
            {
                continue;
            }
            // The window starts at the record upTo + 1, never taken, and above() after it.
            sendAck(state.source,
                    state.senderStart,
                    state.messageId,
                    state.upTo,
                    state.window.above() << 1U);
            state.ackDue = false;
            state.lastAck = now;
        }
    }

    /**
     * @brief Forgets every stream of a node; its records are new again, so a stream is forgotten
     *        only with its node, not on a loss of the link: a record taken whose ack was lost
     *        would be delivered twice
     * @param source The node
     */
    void forget(NodeId source);

    /**
     * @brief Get what the receiver dropped
     * @return The counts since it was made; refusedFull is not used
     */
    [[nodiscard]] ReliableCounters counters() const;

  private:
    /** @brief The stream of a source and a message type, whatever its start, or nullptr */
    [[nodiscard]] ReliableReceiveState *findOfType(NodeId source, std::uint32_t messageId);
    /** @brief The stream of a record: its source, its type and its start, or nullptr */
    [[nodiscard]] ReliableReceiveState *findOfRecord(NodeId source,
                                                     const ReliableRecordView &record);

    std::span<ReliableReceiveState> m_states;
    ReliableCounters m_counters{};
};

} // namespace quadrille::datalink
