#pragma once

#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_record_view.hpp"
#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/models/service_link.hpp"
#include "datalink/services/abs_datalink_service.hpp"
#include "datalink/services/reliable_stream.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

class AbsDatalinkServicePort;
class DatalinkManager;

/** @brief Why a sender of the reliable delivery did not keep a message */
enum class ReliableSendResult : std::uint8_t
{
    OK,        ///< Kept until its destination acknowledges it, and sent by the thread of datalink
    TOO_LARGE, ///< Larger than RELIABLE_PAYLOAD_SIZE once encoded: dropped
    /** @brief The destination is not in the table of the nodes: dropped, counted in
     *         ReliableCounters::refusedUnknownNode */
    UNKNOWN_NODE,
    /** @brief No stream is free for a new destination: dropped, counted in
     *         ReliableCounters::refusedNoStream */
    NO_STREAM,
    /** @brief The stream of the destination has no place: dropped, counted in
     *         ReliableCounters::refusedFull */
    FULL,
    /** @brief The sender is a second one of its type, refused by its manager: it never sends */
    NOT_LINKED
};

/**
 * @brief What every sender of the reliable delivery of a message type shares: its streams, one per
 *        destination at once, run by its manager in the thread of datalink
 *
 * A service of its manager, claimed as {RELIABLE_SENDER, the id of the type}. A stream keeps the
 * records of one target node, numbered one after the other, each until the target acknowledges
 * it (ReliableStream). Each turn, the due records of each stream whose target is heard go, oldest
 * first, as ReliableRecord to that node, ACKED, into the room of the first hop towards it. A
 * target lost keeps its records; a target that appears, again or restarted, gets every record held
 * at once; a target forgotten from the table calls onTargetForgotten(). A ReliableAck of the type
 * from a target frees the records it covers in the stream of that target, when it is for the start
 * number of this node.
 *
 * A stream opened, for a new destination or for one forgotten then known again, numbers its
 * records from the greatest number the sender reached in this run, in any of its streams: a
 * destination that kept its stream of this sender never takes the new records for duplicates.
 *
 * @note Made at start-up, once the manager is started, as a member of its owner: neither copied nor
 *       moved, since the manager keeps its address. The final class links it last in its
 *       constructor, and unlinks it first in its destructor: link(), unlink(). A second sender of
 *       the same type is refused,
 *       logged as an error by the manager, never called: isLinked() tells, and every send answers
 *       NOT_LINKED.
 * @note Logs nothing: a failure is returned to the caller of a send, which decides.
 * @note Not destroyed while its manager runs its thread, nor after its manager.
 */
class ReliableSenderBase : public AbsDatalinkService
{
  public:
    ReliableSenderBase(const ReliableSenderBase &) = delete;
    ReliableSenderBase(ReliableSenderBase &&) = delete;
    ReliableSenderBase &operator=(const ReliableSenderBase &) = delete;
    ReliableSenderBase &operator=(ReliableSenderBase &&) = delete;

    /**
     * @brief Tell whether the sender is linked in its manager
     * @return False before link(), after unlink(), and when a sender of the same type was linked
     *         before it: this one never sends
     */
    [[nodiscard]] bool isLinked() const;

    /**
     * @brief Get what the sender refused or dropped
     * @note In any thread but an interrupt, the lock of datalink not held: read under the lock,
     *       taken through AbsDatalinkServicePort::runLocked(), which also wakes the thread. Never
     *       from a method of a service of the manager.
     * @return The counts since it was made: refusedFull, droppedForgotten, refusedUnknownNode and
     *         refusedNoStream; the others are not used
     */
    [[nodiscard]] ReliableCounters counters() const;

    /**
     * @brief Get how many records the sender holds: kept until acknowledged, over all its streams
     * @note The same threading as counters(): read under the lock, through
     *       AbsDatalinkServicePort::runLocked(); never from a method of a service of the manager.
     * @return The records held; 0 once each was acknowledged, or dropped when its node was
     *         forgotten
     */
    [[nodiscard]] std::uint32_t held() const;

  protected:
    /**
     * @brief Constructor: gives each stream its places, closed; the sender is not linked
     * @note The final class links it with link(), as the last statement of its constructor: the
     *       thread of datalink never calls an object not yet whole.
     * @param manager The manager; must outlive the sender
     * @param messageId The id of the type sent
     * @param storage The streams, and as many places of records for each, emptied here
     *                (ReliableSenderBuffers); must outlive the sender
     */
    ReliableSenderBase(DatalinkManager &manager,
                       std::uint32_t messageId,
                       ReliableSenderStorage storage);

    /** @brief Unlinks the sender, if the final class did not: the manager calls it no more */
    ~ReliableSenderBase();

    /**
     * @brief Link the sender in its manager, unless a sender of the type is
     * @note Called once, by the final class, as the last statement of its constructor, the lock of
     *       datalink not held: from then on, the thread of datalink calls the sender, overrides
     *       included, so every member they read must be made before. A scan of the nodes already
     *       in the table, or a stream opened at start, comes after link(), through
     *       AbsDatalinkServicePort::runLocked(): a node that appears in between is told to the
     *       sender as well, and streamOf() before openStream() keeps it from a second stream.
     * @note A sender of the type already linked: logged as an error by the manager, isLinked()
     *       answers false, and the sender is never called.
     */
    void link();

    /**
     * @brief Unlink the sender from its manager; nothing if it is not linked
     * @note Called by the final class as the first statement of its destructor, the lock of
     *       datalink not held: the thread of datalink no longer calls the sender while its members
     *       are destroyed. The destructor of this class calls it again, which does nothing.
     */
    void unlink();

    /**
     * @brief Keep an encoded record for a node, in its stream, or in a stream opened for it
     * @note In any thread but an interrupt, the lock of datalink not held: takes it through
     *       AbsDatalinkServicePort::runLocked(), then wakes the thread, which sends. Never from a
     *       method of a service of the manager. Logs nothing, the failure being returned.
     * @param destination The node, in the table of the nodes; lost, the record waits until it
     *                    is heard again
     * @param payload The encoded message; copied
     * @return OK when kept, else why it is dropped: TOO_LARGE, UNKNOWN_NODE, NO_STREAM, FULL or
     *         NOT_LINKED
     */
    [[nodiscard]] ReliableSendResult pushTo(NodeId destination,
                                            std::span<const std::uint8_t> payload);

    /**
     * @brief Find the open stream of a target
     * @note The lock held: from a method of AbsDatalinkService, or in a call of
     *       AbsDatalinkServicePort::runLocked().
     * @param target The node
     * @return The stream whose target it is, or nullptr
     */
    [[nodiscard]] ReliableStream *streamOf(NodeId target);

    /**
     * @brief Open a closed stream, numbered from the greatest number the sender reached in this
     *        run
     * @note The lock held: from a method of AbsDatalinkService, or in a call of
     *       AbsDatalinkServicePort::runLocked(). A target has one stream at most: streamOf() first.
     * @param target The node it sends to, if any; a stream with none sends nothing
     * @return The stream opened, with no record, or nullptr when every stream is open
     */
    [[nodiscard]] ReliableStream *openStream(std::optional<NodeId> target);

    /**
     * @brief Keep an encoded record in an open stream, numbered after its last
     * @note The lock held: from a method of AbsDatalinkService, or in a call of
     *       AbsDatalinkServicePort::runLocked(). Counts a FULL in refusedFull.
     * @param stream One of the streams of the sender, open
     * @param payload The encoded message; copied
     * @return OK when kept, else TOO_LARGE or FULL
     */
    [[nodiscard]] ReliableSendResult pushInto(ReliableStream &stream,
                                              std::span<const std::uint8_t> payload);

    /**
     * @brief The target of an open stream is forgotten from the table of the nodes
     * @note In the thread of datalink, the lock held. By default, the stream is closed, free for
     *       another destination, and the records it held are counted in droppedForgotten.
     * @param stream The stream whose target is forgotten
     */
    virtual void onTargetForgotten(ReliableStream &stream);

    /**
     * @brief Count a destination the sender found no free stream for, in refusedNoStream
     * @note The lock held: from a method of AbsDatalinkService, or in a call of
     *       AbsDatalinkServicePort::runLocked().
     */
    void countNoStream();

    /**
     * @brief Get the manager, as it serves its services
     * @return The port of the manager
     */
    AbsDatalinkServicePort &port();

    // AbsDatalinkService: in the thread of datalink, the lock held. An override calls these.

    /**
     * @brief Takes a ReliableAck of the type from the target of an open stream, and frees the
     *        records it covers; one for another start of this node frees nothing
     */
    [[nodiscard]] bool onMessage(NodeId source,
                                 std::uint32_t messageId,
                                 std::span<const std::uint8_t> payload,
                                 time::TimePoint<time::SystemClock> now) override;

    /**
     * @brief Makes every record held for the node due at once, if it is a target
     */
    void onNodeAppeared(NodeId node, NodeType type) override;

    /**
     * @brief Nothing: the stream of a target lost keeps its records, and sends none until it is
     *        heard again
     */
    void onNodeLost(NodeId node, NodeType type) override;

    /**
     * @brief Calls onTargetForgotten() for the stream of the node, if it is a target
     */
    void onNodeForgotten(NodeId node) override;

    /**
     * @brief Offers the due records of each open stream whose target is heard
     */
    void process(time::TimePoint<time::SystemClock> now) override;

  private:
    /** @brief pushTo(), the lock held */
    [[nodiscard]] ReliableSendResult pushToLockHeld(NodeId destination,
                                                    std::span<const std::uint8_t> payload);

    /** @brief Send a record to a target, if the first hop towards it has room; the lock held */
    [[nodiscard]] bool sendRecord(NodeId target,
                                  const ReliableRecordView &record,
                                  time::TimePoint<time::SystemClock> now);

    DatalinkManager &m_manager;
    AbsDatalinkServicePort &m_port;
    /** @brief Under the lock: written by the thread of datalink and by pushTo() */
    std::span<ReliableStream> m_streams;
    /** @brief The number a stream opened starts at: the greatest nextNumber() of the streams in
     *         this run; under the lock */
    std::uint32_t m_highWater{1};
    ReliableCounters m_counters{}; ///< Under the lock
    ServiceLink m_link;
    /** @brief Written by link() and unlink(), in the thread that makes or destroys the sender */
    bool m_linked{false};
};

} // namespace quadrille::datalink
