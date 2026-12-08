#pragma once

#include "datalink/models/reliable_record_slot.hpp"
#include "datalink/services/reliable_stream.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

class DatalinkManager;

/** @brief Why GroundSender::send() did not keep a message */
enum class GroundSendResult : std::uint8_t
{
    OK, ///< Kept until the backend acknowledges it, and sent by the thread of datalink
    /** @brief No place: dropped, and counted in ReliableCounters::refusedFull; or the sender is a
     *         second one of its type, which never sends, and is not counted */
    BUFFER_FULL,
    TOO_LARGE ///< Larger than RELIABLE_PAYLOAD_SIZE once encoded: dropped
};

/**
 * @brief What a GroundSender of any message type shares: its ReliableStream, linked in its manager,
 *        which runs it in the thread of datalink
 * @note Made at start-up, as a member of its owner: neither copied nor moved, since the manager
 *       keeps its address. A second sender of a type already sent is logged as an error, and
 *       never sends: its send() answers BUFFER_FULL.
 * @note Not destroyed while its manager is started, nor after its manager: the thread of
 *       datalink sends its records.
 */
class GroundSenderBase
{
  public:
    GroundSenderBase(const GroundSenderBase &) = delete;
    GroundSenderBase(GroundSenderBase &&) = delete;
    GroundSenderBase &operator=(const GroundSenderBase &) = delete;
    GroundSenderBase &operator=(GroundSenderBase &&) = delete;

  protected:
    /**
     * @brief Constructor: links the sender in its manager, unless the id is already sent
     * @param manager The manager of the sender; must outlive it
     * @param messageId The id of the message it sends
     * @param slots The places of its records, emptied here; must outlive it
     */
    GroundSenderBase(DatalinkManager &manager,
                     std::uint32_t messageId,
                     std::span<ReliableRecordSlot> slots);

    /** @brief The manager sends its records no more */
    ~GroundSenderBase();

    /**
     * @brief Keeps an encoded message, under the lock of the manager, and wakes its thread
     * @note From any thread, never from an interrupt.
     * @param payload The encoded message, at most RELIABLE_PAYLOAD_SIZE bytes; copied
     * @return OK when kept, else why it is dropped
     */
    [[nodiscard]] GroundSendResult push(std::span<const std::uint8_t> payload);

  private:
    friend class DatalinkManager;

    DatalinkManager &m_manager;
    ReliableStream m_stream; ///< Under the lock of the manager
    bool m_linked{false};    ///< Linked in the manager: not a second sender of its type
    GroundSenderBase *m_next{nullptr};
};

} // namespace quadrille::datalink
