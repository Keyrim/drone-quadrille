#pragma once

#include "bulk_memory_link.hpp"
#include "capture_log_sink.hpp"
#include "memory_link.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/link_timing.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/services/abs_datalink_service_port.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/manual_active_object.hpp>
#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace quadrille::datalink
{

/**
 * @brief Three nodes over links in memory, run in the thread of the test: a drone, a ground and a
 *        gateway, on clocks that move only when the test says
 *
 * The drone and the ground are joined by a link; the gateway has a link towards each, joined by
 * connectThroughGateway() in place of the link between them. Each link has a side for the bulk
 * blocks, which a test joins itself. The managers are started by SetUp(),
 * and nothing runs until the test settles them or moves the time: a test makes its watches
 * first, then lets the nodes greet and announce each other.
 *
 * The thread of each node is an act::ao::ManualActiveObject, run by settle(); the clocks of
 * every node, of datalink and of its logs, are two act::timer::ManualTimerManager.
 */
class DatalinkFixture : public ::testing::Test
{
  public:
    static constexpr NodeId DRONE_ID = 0xD1;   ///< The identity of the drone
    static constexpr NodeId GROUND_ID = 0xB1;  ///< The identity of the ground
    static constexpr NodeId GATEWAY_ID = 0xC1; ///< The identity of the gateway
    /** @brief The address of the link of the drone */
    static constexpr Neighbour DRONE_ADDRESS = 1;
    /** @brief The address of the link of the ground; the link of the gateway towards the drone
     *         has it too */
    static constexpr Neighbour GROUND_ADDRESS = 2;
    /** @brief The address of the link of the gateway towards the ground */
    static constexpr Neighbour GATEWAY_GROUND_SIDE = 3;
    /** @brief The start number of the drone, and of the blocks a test makes for a node */
    static constexpr std::uint32_t FIRST_START = 1;
    /** @brief The start number of the ground: each node meets the others with a start of its own */
    static constexpr std::uint32_t GROUND_START = 0x100;
    static constexpr std::uint32_t GATEWAY_START = 0x200; ///< The start number of the gateway
    /** @brief The start number of a node a test adds, held by no other */
    static constexpr std::uint32_t EXTRA_START = 0x300;
    static constexpr std::size_t NODES = 8;      ///< The table of a node, unless made smaller
    static constexpr std::size_t NEIGHBOURS = 4; ///< The neighbours of each link layer
    /** @brief The DATA in flight on each link layer */
    static constexpr std::size_t IN_FLIGHT = NEIGHBOURS * MAX_IN_FLIGHT_PER_NEIGHBOUR;
    /** @brief The blocks a node that relays queues: the windows of both its links at once */
    static constexpr std::size_t RELAY_RECEIVED = 4 * MAX_IN_FLIGHT_PER_NEIGHBOUR;
    static constexpr int MAX_SETTLE_ROUNDS = 1000; ///< Beyond, the nodes never settle
    /** @brief The times of every link layer: those of a UART, the quickest */
    static constexpr LinkTiming TIMING = UART_TIMING;

  protected:
    /** @brief An end of a link of a node */
    struct LinkEnd
    {
        Neighbour address{}; ///< Its address
        /** @brief The retry time of its bulk blocks */
        act::os::Clock::duration bulkRetry{TIMING.bulkRetry};
        bool hasBulk{true}; ///< Whether the manager is given its bulk side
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
         * @param clocks The clocks of datalink and of the logs; must outlive the node
         * @param time The display offset of the node; must outlive the node
         * @param self What the node is
         * @param ends The ends of its links, in their order
         * @param capacity The wake-ups its thread holds
         */
        TestNode(time::Clocks clocks,
                 time::TimeManager &time,
                 NodeIdentity self,
                 const std::array<LinkEnd, LINKS> &ends,
                 std::size_t capacity = DatalinkManager::QUEUE_CAPACITY)
            : diag(clocks, sink),
              thread(capacity),
              links(MakeLinks(ends)),
              bulkLinks(MakeBulkLinks(ends)),
              configs(MakeConfigs(ends, links, bulkLinks)),
              manager(clocks, time, diag, thread, configs, self, buffers.storage())
        {
        }

        /**
         * @brief Start the logs, then datalink, then its thread, as a program does
         * @return True if the logs and datalink started
         */
        [[nodiscard]] bool start()
        {
            if (!diag.init() || !manager.init())
            {
                return false;
            }
            thread.start(manager);
            return true;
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

        /**
         * @brief Get the bulk side of a link
         * @param index The index of the link
         * @return Its bulk side, whether the manager has it or not
         */
        BulkMemoryLink &bulkLink(std::size_t index = 0)
        {
            return *bulkLinks.at(index);
        }

        diag::CaptureLogSink sink; ///< The logs of the node
        diag::DiagManager diag;    ///< The diag of the node
        /** @brief The thread, run by the test; before the manager, which posts to it */
        act::ao::ManualActiveObject<DatalinkWakeUp> thread;
        std::array<std::unique_ptr<MemoryLink>, LINKS> links;         ///< Its links
        std::array<std::unique_ptr<BulkMemoryLink>, LINKS> bulkLinks; ///< Their bulk sides
        std::array<LinkConfig, LINKS> configs; ///< Its links, for the manager
        /** @brief The memory of datalink */
        DatalinkBuffers<LINKS, NODE_PLACES, NEIGHBOURS, IN_FLIGHT, RECEIVED> buffers;
        DatalinkManager manager; ///< The datalink of the node

      private:
        /** @brief Makes a link per end */
        static std::array<std::unique_ptr<MemoryLink>, LINKS> MakeLinks(
            const std::array<LinkEnd, LINKS> &ends)
        {
            std::array<std::unique_ptr<MemoryLink>, LINKS> made;
            for (std::size_t i = 0; i < LINKS; ++i)
            {
                made.at(i) = std::make_unique<MemoryLink>(ends.at(i).address);
            }
            return made;
        }

        /** @brief Makes a bulk side per end, of the same address */
        static std::array<std::unique_ptr<BulkMemoryLink>, LINKS> MakeBulkLinks(
            const std::array<LinkEnd, LINKS> &ends)
        {
            std::array<std::unique_ptr<BulkMemoryLink>, LINKS> made;
            for (std::size_t i = 0; i < LINKS; ++i)
            {
                made.at(i) = std::make_unique<BulkMemoryLink>(ends.at(i).address);
            }
            return made;
        }

        /** @brief Gives each link to the manager, with TIMING and the retry time of its end */
        static std::array<LinkConfig, LINKS> MakeConfigs(
            const std::array<LinkEnd, LINKS> &ends,
            const std::array<std::unique_ptr<MemoryLink>, LINKS> &links,
            const std::array<std::unique_ptr<BulkMemoryLink>, LINKS> &bulkLinks)
        {
            std::array<LinkConfig, LINKS> made{};
            for (std::size_t i = 0; i < LINKS; ++i)
            {
                LinkTiming timing = TIMING;
                timing.bulkRetry = ends.at(i).bulkRetry;
                made.at(i) =
                    LinkConfig{.link = links.at(i).get(),
                               .bulk = ends.at(i).hasBulk ? bulkLinks.at(i).get() : nullptr,
                               .timing = timing};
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

    /** @brief The thread of a node, as settle() runs it */
    using Thread = act::ao::ManualActiveObject<DatalinkWakeUp>;

    /**
     * @brief Run the thread of a node in settle() too, from now to the end of the test
     * @param thread The thread of the node, started; must outlive the test, or its manager be
     *               stopped and nothing posted to it after
     */
    void settleAlso(Thread &thread)
    {
        m_threads.push_back(&thread);
    }

  public:
    /**
     * @brief Wake the thread of a node up, as a service does: through runLocked(), with nothing to
     *        run
     * @param manager The manager of the node
     */
    static void WakeUp(AbsDatalinkServicePort &manager)
    {
        manager.runLocked(nullptr, [](void * /*context*/) {});
    }

  protected:
    /** @brief Run the turns asked of each node, one per node and round, until none is asked */
    void settle()
    {
        for (int round = 0; round < MAX_SETTLE_ROUNDS; ++round)
        {
            bool ran = false;
            for (Thread *thread : m_threads)
            {
                ran = thread->runOne() || ran;
            }
            if (!ran)
            {
                return;
            }
        }
        ADD_FAILURE() << "the nodes never settle";
    }

    /**
     * @brief Move the clocks, by steps of TICK_PERIOD, settling the nodes after each
     * @param duration How far the clocks move, rounded up to a step
     */
    void advance(act::os::Clock::duration duration)
    {
        for (act::os::Clock::duration elapsed{}; elapsed < duration; elapsed += TICK_PERIOD)
        {
            m_system.advance(TICK_PERIOD);
            settle();
        }
    }

    /** @brief The display offset of every node */
    time::TimeManager m_time;
    act::timer::ManualTimerManager m_system; ///< The system clock of every node
    /** @brief The logical clock of every node: it does not move, datalink has none */
    act::timer::ManualTimerManager m_logical;
    time::Clocks m_clocks{.system = m_system, .logical = m_logical}; ///< Both clocks
    /** @brief The drone, joined to the ground, or to the gateway */
    DroneNode m_drone{m_clocks,
                      m_time,
                      {.id = DRONE_ID, .type = NodeType::FLIGHT_CONTROLLER, .start = FIRST_START},
                      {{{.address = DRONE_ADDRESS}}}};
    /** @brief The ground */
    GroundNode m_ground{m_clocks,
                        m_time,
                        {.id = GROUND_ID, .type = NodeType::BACKEND, .start = GROUND_START},
                        {{{.address = GROUND_ADDRESS}}}};
    /** @brief The gateway: link 0 towards the drone, link 1 towards the ground */
    GatewayNode m_gateway{m_clocks,
                          m_time,
                          {.id = GATEWAY_ID, .type = NodeType::GATEWAY, .start = GATEWAY_START},
                          {{{.address = GROUND_ADDRESS}, {.address = GATEWAY_GROUND_SIDE}}}};
    /**
     * @brief The threads settle() runs, in turn, in the order the blocks go to the ground: the
     *        gateway takes the ACKs of the ground before the next DATA of the drone, as a gateway
     *        whose hop to the ground is the quicker. In the other order, every other window the
     *        drone sends finds the window of the gateway to the ground full, and is dropped there
     *        (NodeLayerCounters::linkRefused), to come again after RELIABLE_RETRY. A real gateway
     * gives no such order: a test that depends on it sets m_threads to the other order too.
     */
    std::vector<Thread *> m_threads{&m_drone.thread, &m_gateway.thread, &m_ground.thread};
};

} // namespace quadrille::datalink
