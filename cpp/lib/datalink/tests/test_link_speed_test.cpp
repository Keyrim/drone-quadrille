#include "link_relay_node.hpp"
#include "link_speed_test.hpp"
#include "memory_link.hpp"
#include "speed_math.hpp"
#include "speed_test_settings.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/utilities/stream_frame.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/active_object.hpp>
#include <act_timer/timer_manager.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    using Clock = std::chrono::steady_clock;
    /** @brief The thread of datalink of a node */
    using Thread = act::ao::ActiveObject<DatalinkWakeUp, DatalinkManager::QUEUE_CAPACITY>;

    constexpr NodeId FLIGHT_CONTROLLER_ID = 0xF1;
    constexpr NodeId GATEWAY_ID = 0xC1;
    constexpr NodeId GROUND_ID = 0xB1;
    constexpr std::uint32_t FLIGHT_CONTROLLER_START = 0x9E37'79B9;
    constexpr std::uint32_t GATEWAY_START = 0x7F4A'7C15;
    constexpr std::uint32_t GROUND_START = 0x3C6E'F372;
    constexpr Neighbour FLIGHT_CONTROLLER_ADDRESS = 1;
    /** @brief The end of the gateway towards the flight controller: its only end, but in a
     *         relay */
    constexpr Neighbour GATEWAY_ADDRESS = 2;
    /** @brief The end of the gateway of a relay towards the ground */
    constexpr Neighbour GATEWAY_GROUND_SIDE = 3;
    constexpr Neighbour GROUND_ADDRESS = 4;
    /** @brief Each end damages one frame in this many, as the board scenario does */
    constexpr std::size_t DAMAGE_ONE_FRAME_IN = 10;
    /** @brief The wait for the peer of a pair: it appears within a few announcements */
    constexpr std::uint32_t PAIR_PEER_WAIT_MS = 5000;
    /** @brief The wait for the peer of a node alone */
    constexpr std::uint32_t ALONE_PEER_WAIT_MS = 200;

    /** @brief Waits in the calling thread */
    void sleepMs(std::uint32_t milliseconds)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
    }

    /** @brief The milliseconds from a time to now, on the clock of the test */
    std::int64_t msSince(Clock::time_point since)
    {
        return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - since).count();
    }

    /** @brief Keeps the lines of the logs of one node, written from its threads */
    class LinesSink final : public diag::AbsLogSink
    {
      public:
        [[nodiscard]] StartResult start() override
        {
            return StartResult::OK;
        }

        void write(std::string_view line) override
        {
            const std::scoped_lock lock{m_mutex};
            m_lines.emplace_back(line);
        }

        /** @return The lines written so far, in order */
        [[nodiscard]] std::vector<std::string> lines() const
        {
            const std::scoped_lock lock{m_mutex};
            return m_lines;
        }

      private:
        mutable std::mutex m_mutex;
        std::vector<std::string> m_lines;
    };

    /**
     * @brief An end of a MemoryLink that tells once it is started: the other end is started only
     *        then, so that its first beacon reaches this end
     */
    class StartedLink final : public AbsLink
    {
      public:
        explicit StartedLink(MemoryLink &link)
            : m_link(link)
        {
        }

        [[nodiscard]] StartResult start(AbsLinkListener &listener) override
        {
            const StartResult result = m_link.start(listener);
            m_started.store(true);
            return result;
        }

        void stop() override
        {
            m_link.stop();
        }

        void receivePending() override
        {
            m_link.receivePending();
        }

        [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> block) override
        {
            return m_link.send(to, block);
        }

        [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> block) override
        {
            return m_link.broadcast(block);
        }

        [[nodiscard]] std::size_t flush() override
        {
            return m_link.flush();
        }

        [[nodiscard]] TransportCounters counters() const override
        {
            return m_link.counters();
        }

        /** @return True once start() was called */
        [[nodiscard]] bool started() const
        {
            return m_started.load();
        }

      private:
        MemoryLink &m_link;
        std::atomic<bool> m_started{false};
    };

    /** @brief One node of the speed test: its logs, its thread and its test */
    template <class TTest = LinkSpeedTest>
    struct Node
    {
        Node(time::Clocks clocks,
             time::TimeManager &time,
             AbsLink &link,
             const LinkSpeedTestOptions &options)
            : diag(clocks, sink),
              test(clocks, time, diag, thread, link, options)
        {
        }

        /** @brief Stop the node: the thread drains no turn into a manager that is gone */
        ~Node()
        {
            stop();
        }

        Node(const Node &) = delete;
        Node &operator=(const Node &) = delete;
        Node(Node &&) = delete;
        Node &operator=(Node &&) = delete;

        /** @brief Start the test, then its thread, as a program does, then run the test */
        LinkSpeedTestResult run()
        {
            if (test.start())
            {
                thread.start(test.manager(), {.name = "datalink"});
            }
            return test.run(&sleepMs);
        }

        /** @brief Stop the test, then its thread */
        void stop()
        {
            test.stop();
            thread.stop();
        }

        LinesSink sink;         ///< The lines of the node, its report among them
        diag::DiagManager diag; ///< The logs of the node
        Thread thread;          ///< The thread of its datalink
        TTest test;             ///< The test, made last: gone first
    };

    /** @brief The relay of the module, on the threads of the laptop: its logs, its thread and its
     *         node, over a link timed as a UART towards the flight controller and one timed as UDP
     *         towards the ground */
    struct Relay
    {
        Relay(time::Clocks clocks,
              time::TimeManager &time,
              MemoryLink &towardsFlightController,
              MemoryLink &towardsGround)
            : diag(clocks, sink),
              node(clocks,
                   time,
                   diag,
                   thread,
                   {{{.link = &towardsFlightController, .timing = UART_TIMING},
                     {.link = &towardsGround, .timing = UDP_TIMING}}},
                   {.id = GATEWAY_ID, .type = NodeType::GATEWAY, .start = GATEWAY_START},
                   PAIR_PEER_WAIT_MS)
        {
        }

        /** @brief Stop the relay: the thread drains no turn into a manager that is gone */
        ~Relay()
        {
            stop();
        }

        Relay(const Relay &) = delete;
        Relay &operator=(const Relay &) = delete;
        Relay(Relay &&) = delete;
        Relay &operator=(Relay &&) = delete;

        /** @brief Start the relay, then its thread, as a program does, then run the relay */
        LinkRelayResult run()
        {
            if (node.start())
            {
                thread.start(node.manager(), {.name = "datalink"});
            }
            return node.run(&sleepMs);
        }

        /** @brief Stop the relay, then its thread */
        void stop()
        {
            node.stop();
            thread.stop();
        }

        LinesSink sink;         ///< The lines of the relay, its report among them
        diag::DiagManager diag; ///< The logs of the relay
        Thread thread;          ///< The thread of its datalink
        LinkRelayNode node;     ///< The relay, made last: gone first
    };

    /**
     * @brief The options of a node of the unit tests, on the path UART
     * @param type The flight controller, or the gateway
     * @param flightControllerSends Whether the flight controller sends
     * @param gatewaySends Whether the gateway sends
     * @param peerWaitMs The longest wait for the peer
     */
    LinkSpeedTestOptions optionsOf(NodeType type,
                                   bool flightControllerSends,
                                   bool gatewaySends,
                                   std::uint32_t peerWaitMs)
    {
        const bool flightController = type == NodeType::FLIGHT_CONTROLLER;
        return LinkSpeedTestOptions{
            .self = {.id = flightController ? FLIGHT_CONTROLLER_ID : GATEWAY_ID,
                     .type = type,
                     .start = flightController ? FLIGHT_CONTROLLER_START : GATEWAY_START},
            .peer = flightController ? NodeType::GATEWAY : NodeType::FLIGHT_CONTROLLER,
            .sends = flightController ? flightControllerSends : gatewaySends,
            .peerSends = flightController ? gatewaySends : flightControllerSends,
            .path = SpeedTestPath::UART,
            .timing = UART_TIMING,
            .baud = SPEED_TEST_BAUD,
            .peerWaitMs = peerWaitMs,
        };
    }

    /**
     * @brief The options of an end of the path CHAIN, both ways
     * @param type The flight controller, over a link timed as a UART, or the ground, over a link
     *             timed as UDP
     */
    LinkSpeedTestOptions chainOptionsOf(NodeType type)
    {
        const bool flightController = type == NodeType::FLIGHT_CONTROLLER;
        return LinkSpeedTestOptions{
            .self = {.id = flightController ? FLIGHT_CONTROLLER_ID : GROUND_ID,
                     .type = type,
                     .start = flightController ? FLIGHT_CONTROLLER_START : GROUND_START},
            .peer = flightController ? NodeType::BACKEND : NodeType::FLIGHT_CONTROLLER,
            .sends = true,
            .peerSends = true,
            .path = SpeedTestPath::CHAIN,
            .timing = flightController ? UART_TIMING : UDP_TIMING,
            .baud = SPEED_TEST_BAUD,
            .peerWaitMs = PAIR_PEER_WAIT_MS,
        };
    }

    /**
     * @brief The options of a node of the pair standing for an end of WIFI, both ways: timed by
     *        UDP_TIMING, no UART on the path
     * @param type The flight controller, or the gateway
     */
    LinkSpeedTestOptions wifiOptionsOf(NodeType type)
    {
        LinkSpeedTestOptions options = optionsOf(type, true, true, PAIR_PEER_WAIT_MS);
        options.path = SpeedTestPath::WIFI;
        options.timing = UDP_TIMING;
        options.baud = 0;
        return options;
    }

    /** @brief What a run of a node gave */
    struct NodeRun
    {
        LinkSpeedTestResult result{};   ///< What run() returned
        std::int64_t endMs{};           ///< When run() returned, from the start of the pair
        std::vector<std::string> lines; ///< The lines of the node
    };

    /** @brief Print the lines of a node, after its run: the report of each node reads apart */
    void print(std::string_view name, const std::vector<std::string> &lines)
    {
        std::cout << "--- " << name << '\n';
        for (const std::string &line : lines)
        {
            std::cout << line;
        }
    }

    /** @brief Tell whether the last line of a node ends with a text */
    bool endsWith(const std::vector<std::string> &lines, std::string_view text)
    {
        if (lines.empty())
        {
            return false;
        }
        std::string_view last = lines.back();
        while (!last.empty() && last.back() == '\n')
        {
            last.remove_suffix(1);
        }
        return last.ends_with(text);
    }

    /** @brief Tell whether a line of a node holds a text */
    bool hasLine(const std::vector<std::string> &lines, std::string_view text)
    {
        return std::ranges::any_of(lines, [text](const std::string &line) {
            return line.find(text) != std::string::npos;
        });
    }

    /**
     * @brief Get the number that ends a line of a node
     * @param lines The lines of the node
     * @param name The text of the line before the number
     * @return The number of the first line that holds the name, 0 when there is none
     */
    std::uint64_t valueOfLine(const std::vector<std::string> &lines, std::string_view name)
    {
        for (const std::string &line : lines)
        {
            const std::size_t at = line.find(name);
            if (at != std::string::npos)
            {
                return std::stoull(line.substr(at + name.size()));
            }
        }
        return 0;
    }

    /** @brief Expect a node that sends and receives to pass: every record sent, and every record
     *         of its peer taken once */
    void expectSentAndReceivedOnce(const NodeRun &node)
    {
        EXPECT_TRUE(node.result.peerMet);
        EXPECT_TRUE(node.result.passed);
        EXPECT_EQ(node.result.taken, LinkSpeedTest::RECORDS);
        EXPECT_EQ(node.result.received, LinkSpeedTest::RECORDS);
        EXPECT_EQ(node.result.duplicates, 0U);
        EXPECT_TRUE(endsWith(node.lines, "speed test: done"));
    }

    /** @brief Expect the report of a node of WIFI: its path, and no theoretical throughput */
    void expectWifiReport(const NodeRun &node)
    {
        EXPECT_TRUE(hasLine(node.lines, "settings: path WIFI"));
        EXPECT_TRUE(hasLine(node.lines, "theoretical: none"));
        EXPECT_FALSE(hasLine(node.lines, "share of the theoretical"));
        EXPECT_FALSE(hasLine(node.lines, "theoretical: bytes"));
    }

    /** @brief What a run of the path CHAIN gave */
    struct ChainRun
    {
        NodeRun flightController;            ///< The end on the flight controller board
        NodeRun ground;                      ///< The end on the ground
        LinkRelayResult relay{};             ///< What run() of the relay returned
        std::vector<std::string> relayLines; ///< The lines of the relay
    };

    /**
     * @brief Run the path CHAIN on the threads of the laptop: the flight controller - the relay
     *        over a pair framed as on a UART, one frame in ten damaged on each end; the relay - the
     *        ground over a pair as over UDP; each node in its own active object and run() in a
     *        thread of its own, both ends sending
     * @param run Where what each node gave is written
     */
    void runChain(ChainRun &run)
    {
        time::TimeManager time;
        ASSERT_TRUE(time.init());
        act::timer::TimerManager timers;
        timers.start({.name = "timers"});
        const time::Clocks clocks{.system = timers, .logical = timers};
        MemoryLink flightControllerEnd{FLIGHT_CONTROLLER_ADDRESS};
        MemoryLink relayUartEnd{GATEWAY_ADDRESS};
        MemoryLink relayUdpEnd{GATEWAY_GROUND_SIDE};
        MemoryLink groundEnd{GROUND_ADDRESS};
        MemoryLink::Connect(flightControllerEnd, relayUartEnd);
        MemoryLink::Connect(relayUdpEnd, groundEnd);
        for (MemoryLink *end : {&flightControllerEnd, &relayUartEnd})
        {
            end->setFramed(true);
            end->flipBitEvery(DAMAGE_ONE_FRAME_IN);
        }
        // On the heap: the memory of three nodes is large for the stack of a test.
        const auto relay = std::make_unique<Relay>(clocks, time, relayUartEnd, relayUdpEnd);
        const auto flightController =
            std::make_unique<Node<>>(clocks,
                                     time,
                                     flightControllerEnd,
                                     chainOptionsOf(NodeType::FLIGHT_CONTROLLER));
        const auto ground =
            std::make_unique<Node<>>(clocks, time, groundEnd, chainOptionsOf(NodeType::BACKEND));
        ASSERT_TRUE(relay->diag.init());
        ASSERT_TRUE(flightController->diag.init());
        ASSERT_TRUE(ground->diag.init());

        // Each end meets the other through the relay, whatever starts first: the beacons come
        // again.
        std::thread relayThread([&] { run.relay = relay->run(); });
        std::thread flightControllerThread(
            [&] { run.flightController.result = flightController->run(); });
        std::thread groundThread([&] { run.ground.result = ground->run(); });
        flightControllerThread.join();
        groundThread.join();
        relayThread.join();
        // Every node is stopped before any goes: a turn that ends sends to ends that stay.
        flightController->stop();
        ground->stop();
        relay->stop();

        run.flightController.lines = flightController->sink.lines();
        run.ground.lines = ground->sink.lines();
        run.relayLines = relay->sink.lines();
        print("flight controller", run.flightController.lines);
        print("relay", run.relayLines);
        print("ground", run.ground.lines);
    }

    /**
     * @brief The two boards, on the threads of the laptop: a flight controller and a gateway over
     *        a pair of MemoryLink framed as on a UART, one frame in ten damaged on each end, each
     *        in its own active object and run() in a thread of its own
     */
    class LinkSpeedTestPair : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
            m_timers.start({.name = "timers"});
            MemoryLink::Connect(m_flightControllerEnd, m_gatewayEnd);
            for (MemoryLink *end : {&m_flightControllerEnd, &m_gatewayEnd})
            {
                end->setFramed(true);
                end->flipBitEvery(DAMAGE_ONE_FRAME_IN);
            }
        }

        /** @brief Give each block as over UDP, a datagram: neither framed nor damaged */
        void setAsOverUdp()
        {
            for (MemoryLink *end : {&m_flightControllerEnd, &m_gatewayEnd})
            {
                end->setFramed(false);
                end->flipBitEvery(0);
            }
        }

        /**
         * @brief Run both nodes, the gateway started first, with the same ways
         * @param flightControllerSends Whether the flight controller sends
         * @param gatewaySends Whether the gateway sends
         */
        void runPair(bool flightControllerSends, bool gatewaySends)
        {
            runPair(optionsOf(NodeType::FLIGHT_CONTROLLER,
                              flightControllerSends,
                              gatewaySends,
                              PAIR_PEER_WAIT_MS),
                    optionsOf(NodeType::GATEWAY,
                              flightControllerSends,
                              gatewaySends,
                              PAIR_PEER_WAIT_MS));
        }

        /**
         * @brief Run both nodes, the gateway started first
         * @param flightControllerOptions The options of the flight controller
         * @param gatewayOptions The options of the gateway
         */
        template <class TTest = LinkSpeedTest>
        void runPair(const LinkSpeedTestOptions &flightControllerOptions,
                     const LinkSpeedTestOptions &gatewayOptions)
        {
            // On the heap: the memory of two nodes is large for the stack of a test.
            const auto gateway =
                std::make_unique<Node<TTest>>(m_clocks, m_time, m_gatewayLink, gatewayOptions);
            const auto flightController = std::make_unique<Node<TTest>>(m_clocks,
                                                                        m_time,
                                                                        m_flightControllerEnd,
                                                                        flightControllerOptions);
            ASSERT_TRUE(gateway->diag.init());
            ASSERT_TRUE(flightController->diag.init());

            const Clock::time_point start = Clock::now();
            std::atomic<bool> gatewayReturned{false};
            std::thread gatewayThread([&] {
                m_gateway.result = gateway->run();
                m_gateway.endMs = msSince(start);
                gatewayReturned.store(true);
            });
            // The flight controller is started once the end of the gateway is: its first beacon
            // reaches the gateway.
            while (!m_gatewayLink.started() && !gatewayReturned.load())
            {
                sleepMs(1);
            }
            std::thread flightControllerThread([&] {
                m_flightController.result = flightController->run();
                m_flightController.endMs = msSince(start);
            });
            flightControllerThread.join();
            gatewayThread.join();
            // Once both returned: each acknowledged the last records of the other meanwhile. Both
            // are stopped before either goes: a turn that ends sends to an end that stays.
            flightController->stop();
            gateway->stop();

            m_flightController.lines = flightController->sink.lines();
            m_gateway.lines = gateway->sink.lines();
            print("flight controller", m_flightController.lines);
            print("gateway", m_gateway.lines);
        }

        time::TimeManager m_time;
        act::timer::TimerManager m_timers;                              ///< Started by SetUp()
        time::Clocks m_clocks{.system = m_timers, .logical = m_timers}; ///< Both clocks
        MemoryLink m_flightControllerEnd{FLIGHT_CONTROLLER_ADDRESS};
        MemoryLink m_gatewayEnd{GATEWAY_ADDRESS};
        StartedLink m_gatewayLink{m_gatewayEnd};
        NodeRun m_flightController;
        NodeRun m_gateway;
    };

    TEST(SpeedMath, TheoreticalAt921600)
    {
        const std::size_t frameBytes =
            speed::recordFrameBytes(std::numeric_limits<NodeId>::max(),
                                    std::numeric_limits<std::uint32_t>::max(),
                                    std::numeric_limits<NodeId>::max() - 1);

        EXPECT_GE(frameBytes, 230U);
        EXPECT_LE(frameBytes, framing::STREAM_FRAME_SIZE);
        const std::uint32_t theoretical = speed::theoretical(921'600, frameBytes);
        EXPECT_GE(theoretical, 68'000U);
        EXPECT_LE(theoretical, 77'000U);
    }

    TEST(SpeedMath, NoOverflowAtTheBounds)
    {
        EXPECT_EQ(speed::bytesPerSecond(2000ULL * RELIABLE_PAYLOAD_SIZE, 1), 384'000'000U);
        EXPECT_EQ(speed::bytesPerSecond(2000ULL * RELIABLE_PAYLOAD_SIZE, 120'000), 3'200U);
        EXPECT_EQ(speed::bytesPerSecond(2000ULL * RELIABLE_PAYLOAD_SIZE, 0), 0U);
        EXPECT_EQ(speed::shareTenths(70'000, 70'000), 1000U);
        EXPECT_EQ(speed::shareTenths(4'000'000'000U, 70'000), 57'142'857U); // no wrap
    }

    TEST(SpeedTestSettings, ThePeersOfEachPath)
    {
        EXPECT_EQ(speedTestPeer(NodeType::FLIGHT_CONTROLLER, SpeedTestPath::UART),
                  NodeType::GATEWAY);
        EXPECT_EQ(speedTestPeer(NodeType::GATEWAY, SpeedTestPath::UART),
                  NodeType::FLIGHT_CONTROLLER);
        EXPECT_FALSE(speedTestPeer(NodeType::BACKEND, SpeedTestPath::UART).has_value());

        EXPECT_EQ(speedTestPeer(NodeType::GATEWAY, SpeedTestPath::WIFI), NodeType::BACKEND);
        EXPECT_EQ(speedTestPeer(NodeType::BACKEND, SpeedTestPath::WIFI), NodeType::GATEWAY);
        EXPECT_FALSE(speedTestPeer(NodeType::FLIGHT_CONTROLLER, SpeedTestPath::WIFI).has_value());

        EXPECT_EQ(speedTestPeer(NodeType::FLIGHT_CONTROLLER, SpeedTestPath::CHAIN),
                  NodeType::BACKEND);
        EXPECT_EQ(speedTestPeer(NodeType::BACKEND, SpeedTestPath::CHAIN),
                  NodeType::FLIGHT_CONTROLLER);
        // The module relays: not an end.
        EXPECT_FALSE(speedTestPeer(NodeType::GATEWAY, SpeedTestPath::CHAIN).has_value());

        EXPECT_EQ(speedTestSends(NodeType::BACKEND), GROUND_SENDS);
    }

    TEST_F(LinkSpeedTestPair, BothWays)
    {
        runPair(true, true);

        expectSentAndReceivedOnce(m_flightController);
        expectSentAndReceivedOnce(m_gateway);
    }

    TEST_F(LinkSpeedTestPair, OneWay)
    {
        runPair(true, false);

        EXPECT_TRUE(m_flightController.result.passed);
        EXPECT_EQ(m_flightController.result.taken, LinkSpeedTest::RECORDS);
        EXPECT_TRUE(m_gateway.result.passed);
        EXPECT_EQ(m_gateway.result.received, LinkSpeedTest::RECORDS);
        EXPECT_EQ(m_gateway.result.duplicates, 0U);
        // Each ends on its own: the sender once acknowledged, the receiver once it took RECORDS,
        // not IDLE_END_MS after the last record, nor at the bound of the run.
        EXPECT_LT(m_gateway.endMs, m_flightController.endMs + (LinkSpeedTest::IDLE_END_MS / 2));
        EXPECT_LT(m_flightController.endMs, LinkSpeedTest::RUN_BOUND_MS / 4);
        EXPECT_LT(m_gateway.endMs, LinkSpeedTest::RUN_BOUND_MS / 4);
    }

    TEST_F(LinkSpeedTestPair, OneWayWithTheLargestWindow)
    {
        // The test of the unit instantiated at the largest window, as the programs do not: they
        // keep the default, for the RAM of the boards.
        using LargestWindowTest = BasicLinkSpeedTest<MAX_WINDOW>;
        LinkSpeedTestOptions flightController =
            optionsOf(NodeType::FLIGHT_CONTROLLER, true, false, PAIR_PEER_WAIT_MS);
        LinkSpeedTestOptions gateway = optionsOf(NodeType::GATEWAY, true, false, PAIR_PEER_WAIT_MS);
        flightController.window = MAX_WINDOW;
        gateway.window = MAX_WINDOW;
        runPair<LargestWindowTest>(flightController, gateway);

        EXPECT_TRUE(m_flightController.result.passed);
        EXPECT_EQ(m_flightController.result.taken, LargestWindowTest::RECORDS);
        EXPECT_TRUE(m_gateway.result.passed);
        EXPECT_EQ(m_gateway.result.received, LargestWindowTest::RECORDS);
        EXPECT_TRUE(hasLine(m_flightController.lines, "settings: window 63"));
        EXPECT_TRUE(hasLine(m_flightController.lines, "settings: datagram size none"));
        EXPECT_GT(valueOfLine(m_flightController.lines, "link layer: roundTrips "), 0U);
    }

    TEST_F(LinkSpeedTestPair, OverUdpTiming)
    {
        setAsOverUdp();
        // The two nodes stand for the ends of WIFI: their types do not matter to the link.
        runPair(wifiOptionsOf(NodeType::FLIGHT_CONTROLLER), wifiOptionsOf(NodeType::GATEWAY));

        expectSentAndReceivedOnce(m_flightController);
        expectSentAndReceivedOnce(m_gateway);
        expectWifiReport(m_flightController);
        expectWifiReport(m_gateway);
    }

    TEST_F(LinkSpeedTestPair, PeerMetButItsRecordsNeverCome)
    {
        // The flight controller waits for the records of a gateway that, by its own options, sends
        // none: it ends after IDLE_END_MS with all of them missing.
        runPair(optionsOf(NodeType::FLIGHT_CONTROLLER, true, true, PAIR_PEER_WAIT_MS),
                optionsOf(NodeType::GATEWAY, true, false, PAIR_PEER_WAIT_MS));

        EXPECT_TRUE(m_flightController.result.peerMet);
        EXPECT_FALSE(m_flightController.result.passed);
        EXPECT_EQ(m_flightController.result.taken, LinkSpeedTest::RECORDS);
        EXPECT_EQ(m_flightController.result.received, 0U);
        EXPECT_TRUE(hasLine(m_flightController.lines, "received: records missing 2000"));
        EXPECT_TRUE(hasLine(m_flightController.lines, "speed test: peer met: "));
        EXPECT_TRUE(endsWith(m_flightController.lines, "speed test: done"));
    }

    TEST(LinkSpeedTest, EndsWithNoPeer)
    {
        time::TimeManager time;
        ASSERT_TRUE(time.init());
        act::timer::TimerManager timers;
        timers.start({.name = "timers"});
        // An end joined to nothing: the beacons of the node go nowhere.
        MemoryLink alone{FLIGHT_CONTROLLER_ADDRESS};
        const auto node =
            std::make_unique<Node<>>(time::Clocks{.system = timers, .logical = timers},
                                     time,
                                     alone,
                                     optionsOf(NodeType::FLIGHT_CONTROLLER,
                                               speedTestSends(NodeType::FLIGHT_CONTROLLER),
                                               speedTestSends(NodeType::GATEWAY),
                                               ALONE_PEER_WAIT_MS));
        ASSERT_TRUE(node->diag.init());

        const Clock::time_point start = Clock::now();
        const LinkSpeedTestResult result = node->run();
        const std::int64_t elapsedMs = msSince(start);
        node->stop();

        EXPECT_FALSE(result.peerMet);
        EXPECT_FALSE(result.passed);
        EXPECT_LT(elapsedMs, LinkSpeedTest::IDLE_END_MS);
        const std::vector<std::string> lines = node->sink.lines();
        EXPECT_TRUE(endsWith(lines, "speed test: no peer"));
        EXPECT_TRUE(hasLine(lines, "transport: droppedCrc")); // the counters print all the same
        print("alone", lines);
    }

    TEST(LinkSpeedTest, ThroughARelay)
    {
        ChainRun run;
        runChain(run);

        expectSentAndReceivedOnce(run.flightController);
        expectSentAndReceivedOnce(run.ground);
        EXPECT_TRUE(run.relay.endsMet);
        EXPECT_GT(run.relay.relayed, 0U);
        EXPECT_TRUE(endsWith(run.relayLines, "relay: done"));
        EXPECT_TRUE(hasLine(run.ground.lines, "settings: path CHAIN"));
    }

} // namespace
} // namespace quadrille::datalink
