#pragma once

#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"

namespace quadrille::datalink
{

class DatalinkManager;

/**
 * @brief The watch of the nodes of a type: a method of its owner is called when one appears, and
 *        another when one is lost
 * @note Made by DatalinkManager::watchNodes(), at start-up, as a member of its owner: neither
 *       copied nor moved, since the manager keeps its address. Once made, it is told of each node
 *       of its type already heard, as if it had just appeared. The methods are called in the
 *       thread of datalink, with no lock of datalink held.
 * @note Not destroyed while its methods may be running, nor after its manager.
 */
class NodeWatch
{
  public:
    /** @brief The manager calls the methods no more */
    ~NodeWatch();

    NodeWatch(const NodeWatch &) = delete;
    NodeWatch(NodeWatch &&) = delete;
    NodeWatch &operator=(const NodeWatch &) = delete;
    NodeWatch &operator=(NodeWatch &&) = delete;

  private:
    friend class DatalinkManager;

    /** @brief Calls a method of the owner with a node */
    using Notify = void (*)(void *owner, NodeId node);

    /**
     * @brief Constructor: links the watch in its manager
     * @param manager The manager of the watch; must outlive it
     * @param type The type of the nodes watched
     * @param owner The object whose methods are called
     * @param onAppeared Calls the method of a node appeared
     * @param onLost Calls the method of a node lost
     */
    NodeWatch(
        DatalinkManager &manager, NodeType type, void *owner, Notify onAppeared, Notify onLost);

    DatalinkManager &m_manager;
    NodeType m_type;
    void *m_owner;
    Notify m_onAppeared;
    Notify m_onLost;
    bool m_new{true};      ///< Not yet told of the nodes already heard
    bool m_pending{false}; ///< To be told of the change being reported
    NodeWatch *m_next{nullptr};
};

} // namespace quadrille::datalink
