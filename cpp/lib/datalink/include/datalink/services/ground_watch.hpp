#pragma once

#include "datalink/types/node_id.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

class DatalinkManager;

/** @brief What the method of a GroundWatch answers: whether it took the record */
enum class TakeResult : std::uint8_t
{
    OK,     ///< Taken: the record is acknowledged to its sender, and never given again
    NO_ROOM ///< Refused, as its owner has no room: the record comes back after RELIABLE_RETRY
};

/**
 * @brief The watch of the records of the reliable delivery of a message type, on a backend: each
 *        record of the type is given once to a method of its owner, in the order it comes
 * @note Made by DatalinkManager::watchGround(), at start-up, as a member of its owner: neither
 *       copied nor moved, since the manager keeps its address. The method is called in the
 *       thread of datalink, with no lock of datalink held. A record is acknowledged once the
 *       method answers OK; while no watch of its type is made, it is not acknowledged.
 * @note Not destroyed while its method may be running, nor after its manager.
 */
class GroundWatch
{
  public:
    /** @brief The manager calls the method no more */
    ~GroundWatch();

    GroundWatch(const GroundWatch &) = delete;
    GroundWatch(GroundWatch &&) = delete;
    GroundWatch &operator=(const GroundWatch &) = delete;
    GroundWatch &operator=(GroundWatch &&) = delete;

  private:
    friend class DatalinkManager;

    /** @brief What the call of a watch did with a payload */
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
     * @brief Constructor: links the watch in its manager, unless the id is already watched
     * @param manager The manager of the watch; must outlive it
     * @param messageId The id of the type watched
     * @param owner The object whose method is called
     * @param deliver Calls the method
     */
    GroundWatch(DatalinkManager &manager, std::uint32_t messageId, void *owner, Deliver deliver);

    DatalinkManager *m_manager{nullptr}; ///< The manager it is linked in; null if it is not
    std::uint32_t m_messageId;
    void *m_owner;
    Deliver m_deliver;
    GroundWatch *m_next{nullptr};
};

} // namespace quadrille::datalink
