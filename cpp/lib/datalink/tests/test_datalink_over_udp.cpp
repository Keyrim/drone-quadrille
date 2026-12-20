#include "free_udp_port.hpp"
#include "test_messages.hpp" // IWYU pragma: keep

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/message_watch.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "test_messages.pb.h"
#include "time/linux/steady_clock_driver.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/active_object.hpp>
#include <act_timer/timer_manager.hpp>

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <list>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string_view>

namespace quadrille::datalink
{
namespace
{

    using std::chrono_literals::operator""s;
    using SendResult = DatalinkManager::SendResult;
    using Deadline = std::chrono::steady_clock::time_point;

    constexpr NodeId GROUND_ID = 0xB1;
    constexpr NodeId FIRST_DRONE_ID = 0xD1;
    constexpr std::uint32_t GROUND_START = 0x100;
    constexpr std::uint32_t FIRST_DRONE_START = 0x200;
    constexpr std::size_t DRONES = 4;
    constexpr std::size_t NODES = 8;
    constexpr std::size_t NEIGHBOURS = 8;
    /** @brief The blocks queued: each beacon of a node of the laptop comes once per interface */
    constexpr std::size_t RECEIVED = 64;

    /** @brief Throws the lines away: the lines of the threads of the nodes are not read */
    class NullLogSink : public diag::AbsLogSink
    {
      public:
        [[nodiscard]] StartResult start() override
        {
            return StartResult::OK;
        }

        void write(std::string_view /*line*/) override
        {
        }
    };

    /** @brief The time from now by which a test expects something */
    Deadline within(std::chrono::steady_clock::duration duration)
    {
        return std::chrono::steady_clock::now() + duration;
    }

    /** @brief The watch of the nodes of a type: those up, and how many times each appeared */
    class Seen
    {
      public:
        Seen(DatalinkManager &manager, NodeType type)
            : m_watch(manager.watchNodes<&Seen::onAppeared, &Seen::onLost>(*this, type))
        {
        }

        /** @brief Wait until count nodes are up; @return false at the deadline */
        bool waitUp(std::size_t count, Deadline deadline)
        {
            std::unique_lock guard{m_mutex};
            return m_changed.wait_until(guard, deadline, [&] { return m_up.size() >= count; });
        }

        /** @brief Wait until a node has appeared a number of times; @return false at the
         *         deadline */
        bool waitAppeared(NodeId node, std::size_t times, Deadline deadline)
        {
            std::unique_lock guard{m_mutex};
            return m_changed.wait_until(guard, deadline, [&] { return m_appeared[node] >= times; });
        }

        std::set<NodeId> up()
        {
            const std::scoped_lock guard{m_mutex};
            return m_up;
        }

      private:
        void onAppeared(NodeId node)
        {
            const std::scoped_lock guard{m_mutex};
            m_up.insert(node);
            ++m_appeared[node];
            m_changed.notify_all();
        }

        void onLost(NodeId node)
        {
            const std::scoped_lock guard{m_mutex};
            m_up.erase(node);
            m_changed.notify_all();
        }

        std::mutex m_mutex;
        std::condition_variable m_changed;
        std::set<NodeId> m_up;
        std::map<NodeId, std::size_t> m_appeared;
        NodeWatch m_watch;
    };

    /** @brief Keeps the source and the value of each acknowledged message its watch is given */
    class Receiver
    {
      public:
        explicit Receiver(DatalinkManager &manager)
            : m_watch(manager.watchMessages<datalink_test_TestAcked, &Receiver::onMessage>(*this))
        {
        }

        /** @brief Wait for a message from count nodes; @return false after 2 s */
        bool waitFrom(std::size_t count)
        {
            std::unique_lock guard{m_mutex};
            return m_changed.wait_for(guard, 2s, [&] { return m_values.size() >= count; });
        }

        std::map<NodeId, std::uint32_t> values()
        {
            const std::scoped_lock guard{m_mutex};
            return m_values;
        }

      private:
        void onMessage(NodeId source, const datalink_test_TestAcked &message)
        {
            const std::scoped_lock guard{m_mutex};
            m_values[source] = message.value;
            m_changed.notify_all();
        }

        std::mutex m_mutex;
        std::condition_variable m_changed;
        std::map<NodeId, std::uint32_t> m_values;
        MessageWatch m_watch;
    };

    /**
     * @brief One node on real threads, started: its logs, its thread, its link over UDP, its
     *        manager, and what the test reads of it, the nodes of each type it sees and the
     *        messages it receives
     * @note Its manager is stopped before the watches go.
     */
    class UdpNode
    {
      public:
        UdpNode(time::Clocks clocks,
                time::TimeManager &time,
                std::uint16_t discoveryPort,
                NodeIdentity self)
            : m_diag(time, m_sink),
              m_link(m_diag, discoveryPort),
              m_manager(clocks, time, m_diag, m_thread, m_links, self, m_buffers.storage()),
              m_started(m_diag.init() && m_manager.init()),
              m_drones(m_manager, NodeType::FLIGHT_CONTROLLER),
              m_backends(m_manager, NodeType::BACKEND),
              m_receiver(m_manager)
        {
            // As a program does: once datalink started.
            if (m_started)
            {
                m_thread.start(m_manager, {.name = "datalink"});
            }
        }

        ~UdpNode()
        {
            m_manager.stop();
            m_thread.stop();
        }

        UdpNode(const UdpNode &) = delete;
        UdpNode(UdpNode &&) = delete;
        UdpNode &operator=(const UdpNode &) = delete;
        UdpNode &operator=(UdpNode &&) = delete;

        /** @return true if the logs and datalink started */
        [[nodiscard]] bool started() const
        {
            return m_started;
        }

        DatalinkManager &manager()
        {
            return m_manager;
        }

        Seen &drones()
        {
            return m_drones;
        }

        Seen &backends()
        {
            return m_backends;
        }

        Receiver &receiver()
        {
            return m_receiver;
        }

      private:
        NullLogSink m_sink;
        diag::DiagManager m_diag;
        /** @brief Before the manager, which posts to it */
        act::ao::ActiveObject<DatalinkWakeUp, DatalinkManager::QUEUE_CAPACITY> m_thread;
        UdpLink m_link;
        std::array<LinkConfig, 1> m_links{{{.link = &m_link, .timing = UDP_TIMING}}};
        DatalinkBuffers<1, NODES, NEIGHBOURS, NEIGHBOURS * MAX_IN_FLIGHT_PER_NEIGHBOUR, RECEIVED>
            m_buffers;
        DatalinkManager m_manager;
        bool m_started;
        Seen m_drones;
        Seen m_backends;
        Receiver m_receiver;
    };

    /** @brief The time of the nodes: both clocks real time; made before the nodes */
    class RealTime
    {
      public:
        RealTime()
        {
            EXPECT_TRUE(m_time.init());
            m_timers.start({.name = "timers"});
        }

        /** @return The time of the logs */
        time::TimeManager &time()
        {
            return m_time;
        }

        /** @return The clocks of datalink: one manager for both */
        time::Clocks timers()
        {
            return {.system = m_timers, .logical = m_timers};
        }

      private:
        time::SteadyClockDriver m_system;
        time::SteadyClockDriver m_logical;
        time::TimeManager m_time{m_system, m_logical};
        act::timer::TimerManager m_timers;
    };

    /** @brief What a drone is to the others */
    NodeIdentity droneOf(std::size_t index, std::uint32_t start)
    {
        return {.id = FIRST_DRONE_ID + index, .type = NodeType::FLIGHT_CONTROLLER, .start = start};
    }

    /** @brief Send an acknowledged message of a value to every backend */
    SendResult sendToTheBackend(UdpNode &node, std::uint32_t value)
    {
        datalink_test_TestAcked message = datalink_test_TestAcked_init_zero;
        message.value = value;
        return node.manager().send(Destination::EveryNodeOf(NodeType::BACKEND), message);
    }

    TEST(DatalinkOverUdp, TwoNodesDiscoverEachOther)
    {
        RealTime clocks;
        const std::uint16_t port = freeUdpPort();
        ASSERT_NE(port, 0);

        // No address is given to either: each finds the other by its beacon.
        UdpNode ground{clocks.timers(),
                       clocks.time(),
                       port,
                       {.id = GROUND_ID, .type = NodeType::BACKEND, .start = GROUND_START}};
        UdpNode drone{clocks.timers(), clocks.time(), port, droneOf(0, FIRST_DRONE_START)};
        ASSERT_TRUE(ground.started());
        ASSERT_TRUE(drone.started());

        const Deadline deadline = within(1s);
        EXPECT_TRUE(ground.drones().waitUp(1, deadline));
        EXPECT_TRUE(drone.backends().waitUp(1, deadline));
        EXPECT_EQ(ground.drones().up(), std::set<NodeId>{FIRST_DRONE_ID});
        EXPECT_EQ(drone.backends().up(), std::set<NodeId>{GROUND_ID});
    }

    TEST(DatalinkOverUdp, ARestartedNodeIsFoundAgainOnItsNewPort)
    {
        constexpr std::uint32_t VALUE = 7;
        RealTime clocks;
        const std::uint16_t port = freeUdpPort();
        ASSERT_NE(port, 0);
        UdpNode ground{clocks.timers(),
                       clocks.time(),
                       port,
                       {.id = GROUND_ID, .type = NodeType::BACKEND, .start = GROUND_START}};
        ASSERT_TRUE(ground.started());
        std::optional<UdpNode> drone;
        drone.emplace(clocks.timers(), clocks.time(), port, droneOf(0, FIRST_DRONE_START));
        ASSERT_TRUE(drone->started());
        ASSERT_TRUE(ground.drones().waitAppeared(FIRST_DRONE_ID, 1, within(1s)));

        // Stopped and made again: a new start, and a new socket of the data, on a port the system
        // picks again.
        drone.reset();
        drone.emplace(clocks.timers(), clocks.time(), port, droneOf(0, FIRST_DRONE_START + 1));
        ASSERT_TRUE(drone->started());

        EXPECT_TRUE(ground.drones().waitAppeared(FIRST_DRONE_ID,
                                                 2,
                                                 within(UDP_TIMING.beaconPeriod + LOST_AFTER)));
        ASSERT_TRUE(drone->backends().waitUp(1, within(1s)));
        EXPECT_EQ(sendToTheBackend(*drone, VALUE), SendResult::OK);
        ASSERT_TRUE(ground.receiver().waitFrom(1));
        EXPECT_EQ(ground.receiver().values().at(FIRST_DRONE_ID), VALUE);
    }

    TEST(DatalinkOverUdp, FiveNodesAllSeeEachOther)
    {
        RealTime clocks;
        const std::uint16_t port = freeUdpPort();
        ASSERT_NE(port, 0);
        UdpNode ground{clocks.timers(),
                       clocks.time(),
                       port,
                       {.id = GROUND_ID, .type = NodeType::BACKEND, .start = GROUND_START}};
        ASSERT_TRUE(ground.started());
        // A list: a node is neither copied nor moved.
        std::list<UdpNode> drones;
        for (std::size_t i = 0; i < DRONES; ++i)
        {
            ASSERT_TRUE(drones
                            .emplace_back(clocks.timers(),
                                          clocks.time(),
                                          port,
                                          droneOf(i, FIRST_DRONE_START + i))
                            .started());
        }

        const Deadline deadline = within(2s);
        EXPECT_TRUE(ground.drones().waitUp(DRONES, deadline));
        std::uint32_t value = 0;
        for (UdpNode &drone : drones)
        {
            EXPECT_TRUE(drone.backends().waitUp(1, deadline));
            EXPECT_TRUE(drone.drones().waitUp(DRONES - 1, deadline));
            EXPECT_EQ(drone.backends().up(), std::set<NodeId>{GROUND_ID});
            EXPECT_FALSE(drone.drones().up().contains(FIRST_DRONE_ID + value));
            EXPECT_EQ(sendToTheBackend(drone, value), SendResult::OK);
            ++value;
        }

        ASSERT_TRUE(ground.receiver().waitFrom(DRONES));
        const auto values = ground.receiver().values();
        for (std::size_t i = 0; i < DRONES; ++i)
        {
            EXPECT_EQ(values.at(FIRST_DRONE_ID + i), i);
        }
    }

} // namespace
} // namespace quadrille::datalink
