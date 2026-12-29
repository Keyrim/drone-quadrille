#pragma once

#include "bulk_memory_link.hpp"
#include "datalink_fixture.hpp"

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/models/bulk_buffers.hpp"
#include "datalink/services/abs_bulk_link.hpp"
#include "datalink/services/bulk_lane.hpp"

#include <array>
#include <cstddef>

namespace quadrille::telemetry
{

/**
 * @brief The nodes of datalink, with the bulk lane of the drone and that of the ground, joined
 * @tparam BLOCKS The blocks the lane of the drone holds
 */
template <std::size_t BLOCKS>
class LanesFixture : public datalink::DatalinkFixture
{
  protected:
    LanesFixture()
    {
        datalink::BulkMemoryLink::Connect(m_droneBulkLink, m_groundBulkLink);
    }

    /** @brief Cut the drone from the ground, or join them again; what is sent meanwhile is lost */
    void setLinkDown(bool down)
    {
        m_drone.link().setDown(down);
        m_droneBulkLink.setDown(down);
        m_groundBulkLink.setDown(down);
    }

    datalink::BulkMemoryLink m_droneBulkLink{DRONE_ADDRESS};
    datalink::BulkMemoryLink m_groundBulkLink{GROUND_ADDRESS};
    datalink::BulkBuffers<BLOCKS, 0> m_droneBlocks;
    datalink::BulkBuffers<datalink::MAX_BULK_SLOTS, 2> m_groundBlocks;
    std::array<datalink::AbsBulkLink *, 1> m_droneBulkLinks{&m_droneBulkLink};
    std::array<datalink::AbsBulkLink *, 1> m_groundBulkLinks{&m_groundBulkLink};
    datalink::BulkLane m_droneLane{
        m_drone.manager, m_droneBulkLinks, m_droneBlocks.storage(), datalink::BULK_UART_RETRY};
    datalink::BulkLane m_groundLane{
        m_ground.manager, m_groundBulkLinks, m_groundBlocks.storage(), datalink::BULK_UART_RETRY};
};

} // namespace quadrille::telemetry
