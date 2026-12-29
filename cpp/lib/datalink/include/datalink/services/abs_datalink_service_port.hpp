#pragma once

#include "datalink/models/destination.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/route.hpp"
#include "datalink/services/node_layer.hpp"
#include "datalink/types/delivery.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"

#include <act_os/clock.hpp>

#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief What a manager of datalink gives the services above its node layer (AbsDatalinkService)
 *
 * The lock of datalink is not recursive: a mutex of the OS on the laptop, a mutex of FreeRTOS on
 * the boards. So each call says where it may be made, by whether the caller holds the lock:
 *
 * - In the thread of datalink, the lock held, from a method of AbsDatalinkService:
 *   sendFromService(), hasRoomTowards(), isHeard(), routeTowards(), callUnlocked(),
 *   countMalformed().
 * - The lock held by the caller, in the thread of datalink from a method of AbsDatalinkService, or
 *   in any thread in the call of runLocked(): isKnownLockHeld(), forEachNodeOfLockHeld().
 * - Anywhere, an interrupt included: links(), wake().
 * - In any thread but an interrupt, the lock not held by the caller: isKnown(), forEachNodeOf(),
 *   runLocked(). They take the lock themselves. In the thread of datalink, this is only in the
 *   call of callUnlocked().
 *
 * Two entry points for each question on the table, rather than one that finds out whether its
 * caller holds the lock: the lock tells no owner, and a flag set by the thread while it runs the
 * services would be read, unguarded, by the other threads too, which would then skip the lock.
 * A call made where it may not be deadlocks, or reads the table unguarded.
 *
 * @note The table of the nodes is written by the thread of datalink only, under the lock: what a
 *       call reads of it holds until the lock is released.
 */
class AbsDatalinkServicePort
{
  public:
    /** @brief A call made under the lock, or with the lock released, given its context */
    using CallOut = void (*)(void *context);

    /**
     * @brief A visit of a node of the table
     * @param context The context given with the visitor
     * @param node The node
     * @param lost True when the node is lost, but still in the table
     */
    using NodeVisitor = void (*)(void *context, NodeId node, bool lost);

  public:
    /**
     * @brief Send a message straight to the node layer
     * @note In the thread of datalink, from a method of AbsDatalinkService.
     * @note The lock is released while a frame goes to a link, and taken back before it returns,
     *       as in callUnlocked(): what other threads write under the lock may have changed across
     *       the call, the own state of the service through runLocked() for instance. The table of
     *       the nodes has not: only the thread of datalink writes it.
     * @param destination A node, or every node of a type
     * @param messageId The id of the message
     * @param delivery How each link carries it
     * @param payload The encoded message, at most PAYLOAD_SIZE bytes
     * @param now The time
     * @return What NodeLayer::send() answers; what it drops, it counts
     */
    [[nodiscard]] virtual NodeLayer::SendResult sendFromService(
        const Destination &destination,
        std::uint32_t messageId,
        Delivery delivery,
        std::span<const std::uint8_t> payload,
        act::os::Clock::time_point now) = 0;

    /**
     * @brief Tell whether an ACKED message to a node would be taken by the first hop now
     * @note In the thread of datalink, from a method of AbsDatalinkService.
     * @param node The node
     * @return What NodeLayer::hasRoomTowards(NodeId) answers: false for a node lost or not in the
     *         table
     */
    [[nodiscard]] virtual bool hasRoomTowards(NodeId node) const = 0;

    /**
     * @brief Tell whether a node is heard
     * @note In the thread of datalink, from a method of AbsDatalinkService.
     * @param node The node
     * @return True when the node is in the table and not lost
     */
    [[nodiscard]] virtual bool isHeard(NodeId node) const = 0;

    /**
     * @brief Get the route towards a node of a type
     * @note In the thread of datalink, from a method of AbsDatalinkService.
     * @param type The type of the node
     * @return The route of the first node of the type heard in the table; none when none is heard
     */
    [[nodiscard]] virtual std::optional<Route> routeTowards(NodeType type) const = 0;

    /**
     * @brief Make a call out of datalink, a component for instance, with the lock released
     * @note In the thread of datalink, from a method of AbsDatalinkService. The lock is released
     *       around the call and taken back before it returns, as around a watch: the call may use
     *       the manager, and a log may come back into a service of the same manager.
     * @note Once it returns, nothing read under the lock before it still holds: other threads
     *       took the lock meanwhile, in runLocked() for this service or another, send() or a
     *       service linked. Read again the table of the nodes, and the own state of the service
     *       that other threads write.
     * @param context Given to the call
     * @param call The call
     */
    virtual void callUnlocked(void *context, CallOut call) = 0;

    /**
     * @brief Count a payload that does not decode in NodeLayerCounters::malformed, not logged
     * @note In the thread of datalink, from a method of AbsDatalinkService.
     */
    virtual void countMalformed() = 0;

    /**
     * @brief Tell whether a node is in the table, lost or not
     * @note The lock held by the caller: from a method of AbsDatalinkService, or in the call of
     *       runLocked(). Elsewhere, isKnown().
     * @param node The node
     * @return True when the table holds the node
     */
    [[nodiscard]] virtual bool isKnownLockHeld(NodeId node) const = 0;

    /**
     * @brief Visit each node of a type in the table, lost or not
     * @note The lock held by the caller: from a method of AbsDatalinkService, or in the call of
     *       runLocked(). Elsewhere, forEachNodeOf().
     * @param type The type of the nodes
     * @param context Given to the visitor
     * @param visit Called for each node of the type, the lock held
     */
    virtual void forEachNodeOfLockHeld(NodeType type, void *context, NodeVisitor visit) const = 0;

    /**
     * @brief Tell whether a node is in the table, lost or not
     * @note In any thread but an interrupt, the lock not held by the caller: takes it. From a
     *       method of AbsDatalinkService, isKnownLockHeld().
     * @param node The node
     * @return True when the table holds the node
     */
    [[nodiscard]] virtual bool isKnown(NodeId node) const = 0;

    /**
     * @brief Visit each node of a type in the table, lost or not
     * @note In any thread but an interrupt, the lock not held by the caller: takes it. From a
     *       method of AbsDatalinkService, forEachNodeOfLockHeld().
     * @param type The type of the nodes
     * @param context Given to the visitor
     * @param visit Called for each node of the type with the lock held: it copies what it needs,
     *              and calls neither the manager nor a component
     */
    virtual void forEachNodeOf(NodeType type, void *context, NodeVisitor visit) const = 0;

    /**
     * @brief Make a call under the lock, then wake the thread of datalink: what a component
     *        gives a service, from its own thread
     * @note In any thread but an interrupt, the lock not held by the caller: takes it. The call
     *       holds it: it calls neither the manager nor a component, and asks the table through
     *       isKnownLockHeld() and forEachNodeOfLockHeld().
     * @param context Given to the call
     * @param call The call
     */
    virtual void runLocked(void *context, CallOut call) = 0;

    /**
     * @brief Get the links of the node
     * @note Anywhere, an interrupt included: they never change. Takes no lock.
     * @return The links, in the order of their index in a Route; empty when those given to the
     *         manager were not valid
     */
    [[nodiscard]] virtual std::span<const LinkConfig> links() const = 0;

    /**
     * @brief Wake the thread of datalink, for one more turn
     * @note In any thread, or in an interrupt whose priority allows calls to the OS. Takes no lock.
     */
    virtual void wake() = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsDatalinkServicePort() = default;
};

} // namespace quadrille::datalink
