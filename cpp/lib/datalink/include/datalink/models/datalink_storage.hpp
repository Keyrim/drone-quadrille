#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/frame.hpp"
#include "datalink/models/link_layer_storage.hpp"
#include "datalink/models/node_entry.hpp"
#include "datalink/models/reliable_receive_state.hpp"

#include <array>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief The memory a program gives to its DatalinkManager, which uses nothing else
 * @note Made by DatalinkBuffers; must outlive the manager.
 */
struct DatalinkStorage
{
    /** @brief The places of the link layer of each link, in the order of the links */
    std::array<LinkLayerStorage, MAX_LINKS> links{};
    std::span<NodeEntry> nodes; ///< The places of the table of the nodes
    /** @brief The streams of the reliable delivery received, on a backend; empty elsewhere */
    std::span<ReliableReceiveState> groundReceivers;
    std::span<Frame> received; ///< The blocks from the links, waiting for the thread
    std::span<Frame> outgoing; ///< The messages sent, waiting for the thread
};

} // namespace quadrille::datalink
