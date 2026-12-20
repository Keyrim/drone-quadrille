#pragma once

#include "datalink_fixture.hpp"
#include "memory_link.hpp"

#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>

namespace quadrille::datalink
{

/**
 * @brief A ground and three drones over links in memory, run in the thread of the test, as
 *        DatalinkFixture does: the one link of the ground is joined to the link of each drone, one
 *        to several as UDP is, and the beacons of each greet the other
 *
 * The first drone is the drone of DatalinkFixture; the gateway is started but joined to nothing,
 * and not run by settle().
 */
class MultiDroneFixture : public DatalinkFixture
{
  public:
    static constexpr std::size_t DRONES = 3;                   ///< The drones joined to the ground
    static constexpr NodeId SECOND_DRONE_ID = 0xD2;            ///< The identity of the second drone
    static constexpr NodeId THIRD_DRONE_ID = 0xD3;             ///< The identity of the third drone
    static constexpr Neighbour SECOND_DRONE_ADDRESS = 4;       ///< The address of the second drone
    static constexpr Neighbour THIRD_DRONE_ADDRESS = 5;        ///< The address of the third drone
    static constexpr std::uint32_t SECOND_DRONE_START = 0x400; ///< The start of the second drone
    static constexpr std::uint32_t THIRD_DRONE_START = 0x500;  ///< The start of the third drone
    /** @brief The address of the end a drone cut from the ground is joined to */
    static constexpr Neighbour CUT_ADDRESS = 6;
    /** @brief The identity of each drone, in the order of drone() */
    static constexpr std::array<NodeId, DRONES> DRONE_IDS{
        DRONE_ID, SECOND_DRONE_ID, THIRD_DRONE_ID};

  protected:
    /** @brief Start the time and the nodes, then join each drone to the ground */
    void SetUp() override
    {
        DatalinkFixture::SetUp();
        if (HasFatalFailure())
        {
            return;
        }
        ASSERT_TRUE(m_secondDrone.start());
        ASSERT_TRUE(m_thirdDrone.start());
        for (std::size_t i = 0; i < DRONES; ++i)
        {
            MemoryLink::Join(m_ground.link(), drone(i).link());
        }
        m_threads = {&m_drone.thread,
                     &m_secondDrone.thread,
                     &m_thirdDrone.thread,
                     &m_ground.thread};
    }

    /**
     * @brief Get a drone
     * @param index 0 to DRONES - 1
     * @return The drone, of identity DRONE_IDS[index]
     */
    DroneNode &drone(std::size_t index)
    {
        std::array<DroneNode *, DRONES> drones{&m_drone, &m_secondDrone, &m_thirdDrone};
        return *drones.at(index);
    }

    /**
     * @brief Cut a drone from the ground, both ways, or join it again
     * @param index The drone, 0 to DRONES - 1
     * @param cut True to cut it: neither hears the other; false to join it to the ground again
     */
    void cut(std::size_t index, bool cut)
    {
        if (cut)
        {
            MemoryLink::Connect(drone(index).link(), m_cutEnd);
        }
        else
        {
            MemoryLink::Join(m_ground.link(), drone(index).link());
        }
    }

    /** @brief The second drone */
    DroneNode m_secondDrone{
        m_clocks,
        m_time,
        {.id = SECOND_DRONE_ID, .type = NodeType::FLIGHT_CONTROLLER, .start = SECOND_DRONE_START},
        {{{.address = SECOND_DRONE_ADDRESS}}}};
    /** @brief The third drone */
    DroneNode m_thirdDrone{
        m_clocks,
        m_time,
        {.id = THIRD_DRONE_ID, .type = NodeType::FLIGHT_CONTROLLER, .start = THIRD_DRONE_START},
        {{{.address = THIRD_DRONE_ADDRESS}}}};
    /** @brief The end a drone cut from the ground is joined to: it listens to nothing */
    MemoryLink m_cutEnd{CUT_ADDRESS};
};

} // namespace quadrille::datalink
