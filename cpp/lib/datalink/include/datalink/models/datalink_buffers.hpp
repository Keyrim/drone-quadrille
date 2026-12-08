#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/datalink_storage.hpp"
#include "datalink/models/frame.hpp"
#include "datalink/models/in_flight_frame.hpp"
#include "datalink/models/link_layer_storage.hpp"
#include "datalink/models/neighbour_entry.hpp"
#include "datalink/models/node_entry.hpp"
#include "datalink/models/reliable_receive_state.hpp"

#include <array>
#include <cstddef>

namespace quadrille::datalink
{

/**
 * @brief The memory of a DatalinkManager, of the capacities a program chooses, held by value
 * @note A member of the program, or a static, made before the manager and outliving it.
 * @tparam LINKS The links of the node, 1 to MAX_LINKS
 * @tparam NODES The nodes its table holds
 * @tparam NEIGHBOURS The neighbours each link layer knows at once, at least 1
 * @tparam IN_FLIGHT The DATA in flight on each link layer, all its neighbours together; up to
 *                   MAX_IN_FLIGHT_PER_NEIGHBOUR per neighbour are used
 * @tparam GROUND_RECEIVERS The streams of the reliable delivery a backend receives at once, one per
 *                          sender and message type; 0 on a node that is not a backend
 * @tparam RECEIVED The blocks from the links that wait for the thread of datalink,
 *                  RECEIVED_FRAMES by default; a node that relays receives the window of each
 *                  of its links at once
 */
template <std::size_t LINKS,
          std::size_t NODES,
          std::size_t NEIGHBOURS,
          std::size_t IN_FLIGHT,
          std::size_t GROUND_RECEIVERS,
          std::size_t RECEIVED = RECEIVED_FRAMES>
class DatalinkBuffers
{
    static_assert(LINKS >= 1 && LINKS <= MAX_LINKS, "a node has 1 to MAX_LINKS links");
    static_assert(NEIGHBOURS >= 1, "a link layer knows at least one neighbour");
    static_assert(RECEIVED >= 1, "the thread takes the blocks through a queue");

  public:
    /**
     * @brief Get the memory to give to the manager
     * @return The places of each table
     */
    [[nodiscard]] DatalinkStorage storage()
    {
        DatalinkStorage storage{
            .links = {},
            .nodes = m_nodes,
            .groundReceivers = m_groundReceivers,
            .received = m_received,
            .outgoing = m_outgoing,
        };
        for (std::size_t i = 0; i < LINKS; ++i)
        {
            storage.links.at(i) =
                LinkLayerStorage{.neighbours = m_neighbours.at(i), .inFlight = m_inFlight.at(i)};
        }
        return storage;
    }

  private:
    std::array<std::array<NeighbourEntry, NEIGHBOURS>, LINKS> m_neighbours{};
    std::array<std::array<InFlightFrame, IN_FLIGHT>, LINKS> m_inFlight{};
    std::array<NodeEntry, NODES> m_nodes{};
    std::array<ReliableReceiveState, GROUND_RECEIVERS> m_groundReceivers{};
    std::array<Frame, RECEIVED> m_received{};
    std::array<Frame, OUTGOING_FRAMES> m_outgoing{};
};

} // namespace quadrille::datalink
