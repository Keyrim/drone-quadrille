#pragma once

#include "datalink/types/node_id.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

class DatalinkManager;

/**
 * @brief The watch of a message type: the messages of the type that reach the node are given to
 *        a method of its owner
 * @note Made by DatalinkManager::watchMessages(), at start-up, as a member of its owner: neither
 *       copied nor moved, since the manager keeps its address. The method is called in the
 *       thread of datalink, with no lock of datalink held; a message given to it was already
 *       acknowledged by its hop, so it says nothing back.
 * @note Not destroyed while its method may be running, nor after its manager.
 */
class MessageWatch
{
  public:
    /** @brief The manager calls the method no more */
    ~MessageWatch();

    MessageWatch(const MessageWatch &) = delete;
    MessageWatch(MessageWatch &&) = delete;
    MessageWatch &operator=(const MessageWatch &) = delete;
    MessageWatch &operator=(MessageWatch &&) = delete;

  private:
    friend class DatalinkManager;

    /** @brief What the call of a watch did with a payload */
    enum class DeliverResult : std::uint8_t
    {
        OK,       ///< The method got the message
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
    MessageWatch(DatalinkManager &manager, std::uint32_t messageId, void *owner, Deliver deliver);

    DatalinkManager *m_manager{nullptr}; ///< The manager it is linked in; null if it is not
    std::uint32_t m_messageId;
    void *m_owner;
    Deliver m_deliver;
    MessageWatch *m_next{nullptr};
};

} // namespace quadrille::datalink
