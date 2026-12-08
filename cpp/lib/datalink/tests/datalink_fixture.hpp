#pragma once

#include "capture_log_sink.hpp"
#include "manual_clock_driver.hpp"
#include "manual_datalink_driver.hpp"
#include "memory_link.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/link_timing.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace quadrille::datalink
{

/**
 * @brief Three nodes over links in memory, run in the thread of the test: a drone, a ground and a
 *        gateway, on one time whose system clock moves only when the test says
 *
 * The drone and the ground are joined by a link; the gateway has a link towards each, joined by
 * connectThroughGateway() in place of the link between them. The managers are started by SetUp(),
 * and nothing runs until the test settles them or moves the time: a test makes its watches
 * first, then lets the nodes greet and announce each other.
 */
class DatalinkFixture : public ::testing::Test
{
  public:
    static constexpr NodeId DRONE_ID = 0xD1;   ///< The identity of the drone
    static constexpr NodeId GROUND_ID = 0xB1;  ///< The identity of the ground
    static constexpr NodeId GATEWAY_ID = 0xC1; ///< The identity of the gateway
    /** @brief The address of the link of the drone */
    static constexpr Neighbour DRONE_ADDRESS = 1;
    /** @brief The address of the link of the ground, greeted by the drone; the gateway answers
     *         the drone at it too */
    static constexpr Neighbour GROUND_ADDRESS = 2;
    /** @brief The address of the link of the gateway towards the ground */
    static constexpr Neighbour GATEWAY_GROUND_SIDE = 3;
    static constexpr std::uint32_t FIRST_START = 1; ///< The start number of every node
    static constexpr std::size_t NODES = 8;         ///< The table of a node, unless made smaller
    static constexpr std::size_t NEIGHBOURS = 4;    ///< The neighbours of each link layer
    /** @brief The DATA in flight on each link layer */
    static constexpr std::size_t IN_FLIGHT = NEIGHBOURS * MAX_IN_FLIGHT_PER_NEIGHBOUR;
    static constexpr std::size_t GROUND_RECEIVERS = 8; ///< The ground streams a node receives
    /** @brief The blocks a node that relays queues: the windows of both its links at once */
    static constexpr std::size_t RELAY_RECEIVED = 4 * MAX_IN_FLIGHT_PER_NEIGHBOUR;
    static constexpr int MAX_SETTLE_ROUNDS = 1000; ///< Beyond, the nodes never settle
    /** @brief The times of every link layer: those of a UART, the quickest */
    static constexpr LinkTiming TIMING = UART_TIMING;

  protected:
    /** @brief An end of a link of a node */
    struct LinkEnd
    {
        Neighbour address{};                     ///< Its address
        std::optional<Neighbour> fixedNeighbour; ///< The neighbour it greets first, if any
    };

    /**
     * @brief One node: its logs, its thread, its links and its manager
     * @tparam LINKS Its links
     * @tparam NODE_PLACES The nodes its table holds
     * @tparam RECEIVED The blocks it queues for its thread
     */
    template <std::size_t LINKS,
              std::size_t NODE_PLACES = NODES,
              std::size_t RECEIVED = RECEIVED_FRAMES>
    struct TestNode
    {
        /**
         * @brief Constructor; nothing is started
         * @param time The time of the node; must outlive it
         * @param self What the node is
         * @param ends The ends of its links, in their order
         */
        TestNode(time::TimeManager &time, NodeIdentity self, const std::array<LinkEnd, LINKS> &ends)
            : diag(time, sink),
              links(MakeLinks(ends)),
              configs(MakeConfigs(links)),
              manager(time, diag, driver, configs, self, buffers.storage())
        {
        }

        /**
         * @brief Start the logs then datalink
         * @return True if both started
         */
        [[nodiscard]] bool start()
        {
            return diag.init() && manager.init();
        }

        /**
         * @brief Get a link
         * @param index Its index
         * @return The link
         */
        MemoryLink &link(std::size_t index = 0)
        {
            return *links.at(index);
        }

        diag::CaptureLogSink sink;                            ///< The logs of the node
        diag::DiagManager diag;                               ///< The diag of the node
        ManualDatalinkDriver driver;                          ///< The thread, run by the test
        std::array<std::unique_ptr<MemoryLink>, LINKS> links; ///< Its links
        std::array<LinkConfig, LINKS> configs;                ///< Its links, for the manager
        /** @brief The memory of datalink */
        DatalinkBuffers<LINKS, NODE_PLACES, NEIGHBOURS, IN_FLIGHT, GROUND_RECEIVERS, RECEIVED>
            buffers;
        DatalinkManager manager; ///< The datalink of the node

      private:
        /** @brief Makes a link per end */
        static std::array<std::unique_ptr<MemoryLink>, LINKS> MakeLinks(
            const std::array<LinkEnd, LINKS> &ends)
        {
            std::array<std::unique_ptr<MemoryLink>, LINKS> made;
            for (std::size_t i = 0; i < LINKS; ++i)
            {
                made.at(i) =
                    std::make_unique<MemoryLink>(ends.at(i).address, ends.at(i).fixedNeighbour);
            }
            return made;
        }

        /** @brief Gives each link to the manager, with TIMING */
        static std::array<LinkConfig, LINKS> MakeConfigs(
            const std::array<std::unique_ptr<MemoryLink>, LINKS> &links)
        {
            std::array<LinkConfig, LINKS> made{};
            for (std::size_t i = 0; i < LINKS; ++i)
            {
                made.at(i) = LinkConfig{.link = links.at(i).get(), .timing = TIMING};
            }
            return made;
        }
    };

    using DroneNode = TestNode<1>;                          ///< The node of a drone
    using GroundNode = TestNode<1, NODES, RELAY_RECEIVED>;  ///< The node of a ground
    using GatewayNode = TestNode<2, NODES, RELAY_RECEIVED>; ///< The node of a gateway

    /** @brief Start the time, then the three nodes; the drone and the ground are joined */
    void SetUp() override
    {
        ASSERT_TRUE(m_time.init());
        MemoryLink::Connect(m_drone.link(), m_ground.link());
        ASSERT_TRUE(m_drone.start());
        ASSERT_TRUE(m_ground.start());
        ASSERT_TRUE(m_gateway.start());
    }

    /** @brief Join the drone to the gateway, and the gateway to the ground, in place of the link
     *         between the drone and the ground: drone - gateway - ground */
    void connectThroughGateway()
    {
        MemoryLink::Connect(m_drone.link(), m_gateway.link(0));
        MemoryLink::Connect(m_gateway.link(1), m_ground.link());
    }

    /**
     * @brief Run the thread of a node in settle() too, from now to the end of the test
     * @param driver The driver of the node; must outlive the test, or be stopped
     */
    void settleAlso(ManualDatalinkDriver &driver)
    {
        m_drivers.push_back(&driver);
    }

    /** @brief Run the work asked of each node, until none is asked */
    void settle()
    {
        for (int round = 0; round < MAX_SETTLE_ROUNDS; ++round)
        {
            bool ran = false;
            for (ManualDatalinkDriver *driver : m_drivers)
            {
                ran = driver->runPending() || ran;
            }
            if (!ran)
            {
                return;
            }
        }
        ADD_FAILURE() << "the nodes never settle";
    }

    /**
     * @brief Move the system clock, by steps of TICK_PERIOD, settling the nodes after each
     * @param duration How far the clock moves, rounded up to a step
     */
    void advance(time::Duration duration)
    {
        for (time::Duration elapsed{}; elapsed < duration; elapsed += TICK_PERIOD)
        {
            m_system.advance(TICK_PERIOD);
            settle();
        }
    }

    time::ManualClockDriver m_system;              ///< The system clock of every node
    time::ManualClockDriver m_logical;             ///< The logical clock of every node
    time::TimeManager m_time{m_system, m_logical}; ///< The time of every node
    /** @brief The drone, whose link greets the ground, or the gateway */
    DroneNode m_drone{m_time,
                      {.id = DRONE_ID, .type = NodeType::FLIGHT_CONTROLLER, .start = FIRST_START},
                      {{{.address = DRONE_ADDRESS, .fixedNeighbour = GROUND_ADDRESS}}}};
    /** @brief The ground, which answers what it hears */
    GroundNode m_ground{m_time,
                        {.id = GROUND_ID, .type = NodeType::BACKEND, .start = FIRST_START},
                        {{{.address = GROUND_ADDRESS, .fixedNeighbour = std::nullopt}}}};
    /** @brief The gateway: link 0 answers the drone, link 1 greets the ground */
    GatewayNode m_gateway{m_time,
                          {.id = GATEWAY_ID, .type = NodeType::GATEWAY, .start = FIRST_START},
                          {{{.address = GROUND_ADDRESS, .fixedNeighbour = std::nullopt},
                            {.address = GATEWAY_GROUND_SIDE, .fixedNeighbour = GROUND_ADDRESS}}}};
    /**
     * @brief The threads settle() runs, in turn, in the order the blocks go to the ground: the
     *        gateway takes the ACKs of the ground before the next DATA of the drone, as a gateway
     *        whose hop to the ground is the quicker. In the other order, every other window the
     *        drone sends finds the window of the gateway to the ground full, and is dropped there
     *        (NodeLayerCounters::linkRefused), to come again after RELIABLE_RETRY. A real gateway
     * gives no such order: a test that depends on it sets m_drivers to the other order too.
     */
    std::vector<ManualDatalinkDriver *> m_drivers{
        &m_drone.driver, &m_gateway.driver, &m_ground.driver};
};

} // namespace quadrille::datalink
