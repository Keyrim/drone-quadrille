#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/link_layer_counters.hpp"
#include "datalink/models/node_layer_counters.hpp"
#include "datalink/models/transport_counters.hpp"

#include <array>
#include <cstdint>

namespace quadrille::datalink
{

/**
 * @brief What datalink dropped, refused or relayed, since it was made, layer by layer
 * @note The entries of a link past the links of the node stay at zero.
 */
struct DatalinkCounters
{
    /** @brief Per link: what the transport dropped, and the frames longer than FRAME_SIZE */
    std::array<TransportCounters, MAX_LINKS> transport{};
    std::array<LinkLayerCounters, MAX_LINKS> link{}; ///< Per link: what its link layer dropped
    /** @brief Per link: the frames dropped because the queue of the thread was full */
    std::array<std::uint32_t, MAX_LINKS> receivedQueueFull{};
    /** @brief What the node layer relayed and dropped; its `malformed` also counts the messages
     *         whose payload does not decode, for datalink or for their watch */
    NodeLayerCounters node{};
    /** @brief The messages of an id reserved to datalink above the announcement that no
     *         service took: dropped, there is no other taker */
    std::uint32_t notTaken{};
};

} // namespace quadrille::datalink
