#pragma once

#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/models/service_link.hpp"
#include "datalink/services/abs_datalink_service.hpp"
#include "datalink/services/reliable_receive_streams.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

class AbsDatalinkServicePort;
class DatalinkManager;

/**
 * @brief The receiver of the reliable delivery of a message type, on any node: each record of the
 *        type is given once to a method of its owner, and acknowledged to the node that sent it
 *
 * A service of its manager, claimed as {RELIABLE_RECEIVER, the id of the type}. It takes the
 * ReliableRecord of its type, and leaves the others to the next services. It keeps a stream per
 * start of each node that sends to it, in a ReliableReceiveStreams: a record is given to the
 * method once; one too far ahead, or of a new sender with no stream free, is dropped, counted,
 * and comes again. A record the method takes, or whose payload does not decode, is acknowledged,
 * at most once per RELIABLE_ACK_PERIOD per stream, by a ReliableAck to the node that sent it; a
 * duplicate is acknowledged again. A stream is forgotten when its sender is forgotten from the
 * table of the nodes, not when it is lost.
 *
 * @note Made by DatalinkManager::receiveReliable(), at start-up once the manager is started, as a
 *       member of its owner: neither copied nor moved, since the manager keeps its address. A
 *       second receiver of the same type is refused, logged as an error by the manager, never
 *       called: isLinked() tells.
 * @note The method is called in the thread of datalink, with no lock of datalink held.
 * @note Not destroyed while its manager runs its thread, nor after its manager.
 */
class ReliableReceiver final : public AbsDatalinkService
{
  public:
    /** @brief Unlinks the receiver: the manager calls it no more */
    ~ReliableReceiver();

    ReliableReceiver(const ReliableReceiver &) = delete;
    ReliableReceiver(ReliableReceiver &&) = delete;
    ReliableReceiver &operator=(const ReliableReceiver &) = delete;
    ReliableReceiver &operator=(ReliableReceiver &&) = delete;

    /**
     * @brief Tell whether the receiver is linked in its manager
     * @return False when a receiver of the same type was linked before it: this one is never
     *         called
     */
    [[nodiscard]] bool isLinked() const;

    /**
     * @brief Get what the receiver dropped
     * @note In any thread but an interrupt, the lock of datalink not held: read under the lock,
     *       taken through AbsDatalinkServicePort::runLocked(), which also wakes the thread. So
     *       from the method of the owner too, never from a service of the manager.
     * @return The counts since it was made: droppedTooFar and receiversFull; refusedFull is not
     *         used
     */
    [[nodiscard]] ReliableCounters counters() const;

  private:
    friend class DatalinkManager;

    /** @brief What the call of the method did with a payload */
    enum class DeliverResult : std::uint8_t
    {
        OK,       ///< The method took the record
        NO_ROOM,  ///< The method refused the record
        MALFORMED ///< The payload is not a message of the type: the method is not called
    };

    /** @brief Decodes a payload, then calls the method of the owner with it */
    using Deliver = DeliverResult (*)(void *owner,
                                      NodeId source,
                                      std::span<const std::uint8_t> payload);

    /**
     * @brief Constructor: links the receiver in its manager, unless a receiver of the type is
     * @param manager The manager; must outlive the receiver
     * @param messageId The id of the type received
     * @param owner The object whose method is called
     * @param deliver Calls the method
     * @param streams The places of the streams, emptied here; must outlive the receiver
     */
    ReliableReceiver(DatalinkManager &manager,
                     std::uint32_t messageId,
                     void *owner,
                     Deliver deliver,
                     std::span<ReliableReceiveState> streams);

    // AbsDatalinkService: in the thread of datalink, the lock held.
    [[nodiscard]] bool onMessage(NodeId source,
                                 std::uint32_t messageId,
                                 std::span<const std::uint8_t> payload,
                                 time::TimePoint<time::SystemClock> now) override;
    void onNodeAppeared(NodeId node, NodeType type) override;
    void onNodeLost(NodeId node, NodeType type) override;
    void onNodeForgotten(NodeId node) override;
    void process(time::TimePoint<time::SystemClock> now) override;

    /** @brief Send the acknowledgement of a stream to its sender; the lock held */
    void sendAck(NodeId source,
                 std::uint32_t senderStart,
                 std::uint32_t messageId,
                 std::uint32_t upTo,
                 std::uint64_t above,
                 time::TimePoint<time::SystemClock> now);

    DatalinkManager &m_manager;
    AbsDatalinkServicePort &m_port;
    void *m_owner;
    Deliver m_deliver;
    /** @brief Used by the thread of datalink only, the lock held; read under it by counters() */
    ReliableReceiveStreams m_streams;
    ServiceLink m_link;
    /** @brief Written by the constructor only; after m_link, which it links */
    bool m_linked;
};

} // namespace quadrille::datalink
