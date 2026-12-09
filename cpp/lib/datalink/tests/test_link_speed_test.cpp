#include "link_speed_test.hpp"
#include "memory_link.hpp"
#include "speed_math.hpp"
#include "speed_test_settings.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/linux/thread_datalink_driver.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/utilities/stream_frame.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/linux/steady_clock_driver.hpp"
#include "time/services/time_manager.hpp"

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

    constexpr NodeId FLIGHT_CONTROLLER_ID = 0xF1;
    constexpr NodeId GATEWAY_ID = 0xC1;
    constexpr std::uint32_t FLIGHT_CONTROLLER_START = 0x9E37'79B9;
    constexpr std::uint32_t GATEWAY_START = 0x7F4A'7C15;
    constexpr Neighbour FLIGHT_CONTROLLER_ADDRESS = 1;
    constexpr Neighbour GATEWAY_ADDRESS = 2;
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
     * @brief An end of a MemoryLink that tells once it is started: the end that greets is started
     *        only then, so that its thread never reads the listener of this end while it is set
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

        [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> block) override
        {
            return m_link.send(to, block);
        }

        [[nodiscard]] std::optional<Neighbour> fixedNeighbour() const override
        {
            return m_link.fixedNeighbour();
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
    struct Node
    {
        Node(time::TimeManager &time, AbsLink &link, const LinkSpeedTestOptions &options)
            : diag(time, sink),
              test(time, diag, driver, link, options)
        {
        }

        LinesSink sink;              ///< The lines of the node, its report among them
        diag::DiagManager diag;      ///< The logs of the node
        ThreadDatalinkDriver driver; ///< The thread of its datalink
        LinkSpeedTest test;          ///< The test, made last: stopped first
    };

    /**
     * @brief The options of a node of the unit tests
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
            .baud = SPEED_TEST_BAUD,
            .peerWaitMs = peerWaitMs,
        };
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

    /**
     * @brief The two boards, on the threads of the laptop: a flight controller and a gateway over
     *        a pair of MemoryLink framed as on a UART, one frame in ten damaged on each end, each
     *        in its own ThreadDatalinkDriver and run() in a thread of its own
     */
    class LinkSpeedTestPair : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
            MemoryLink::Connect(m_flightControllerEnd, m_gatewayEnd);
            for (MemoryLink *end : {&m_flightControllerEnd, &m_gatewayEnd})
            {
                end->setFramed(true);
                end->flipBitEvery(DAMAGE_ONE_FRAME_IN);
            }
        }

        /**
         * @brief Run both nodes, the gateway, which answers, started first, with the same ways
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
         * @brief Run both nodes, the gateway, which answers, started first
         * @param flightControllerOptions The options of the flight controller
         * @param gatewayOptions The options of the gateway
         */
        void runPair(const LinkSpeedTestOptions &flightControllerOptions,
                     const LinkSpeedTestOptions &gatewayOptions)
        {
            // On the heap: the memory of two nodes is large for the stack of a test.
            const auto gateway = std::make_unique<Node>(m_time, m_gatewayLink, gatewayOptions);
            const auto flightController =
                std::make_unique<Node>(m_time, m_flightControllerEnd, flightControllerOptions);
            ASSERT_TRUE(gateway->diag.init());
            ASSERT_TRUE(flightController->diag.init());

            const Clock::time_point start = Clock::now();
            std::atomic<bool> gatewayReturned{false};
            std::thread gatewayThread([&] {
                m_gateway.result = gateway->test.run(&sleepMs);
                m_gateway.endMs = msSince(start);
                gatewayReturned.store(true);
            });
            // The flight controller greets the gateway: started once the end of the gateway is.
            while (!m_gatewayLink.started() && !gatewayReturned.load())
            {
                sleepMs(1);
            }
            std::thread flightControllerThread([&] {
                m_flightController.result = flightController->test.run(&sleepMs);
                m_flightController.endMs = msSince(start);
            });
            flightControllerThread.join();
            gatewayThread.join();
            // Once both returned: each acknowledged the last records of the other meanwhile. The
            // threads first, so that none sends to an end while its listener is taken away.
            flightController->driver.stop();
            gateway->driver.stop();
            flightController->test.stop();
            gateway->test.stop();

            m_flightController.lines = flightController->sink.lines();
            m_gateway.lines = gateway->sink.lines();
            print("flight controller", m_flightController.lines);
            print("gateway", m_gateway.lines);
        }

        time::SteadyClockDriver m_system;
        time::SteadyClockDriver m_logical;
        time::TimeManager m_time{m_system, m_logical};
        MemoryLink m_flightControllerEnd{FLIGHT_CONTROLLER_ADDRESS, GATEWAY_ADDRESS};
        MemoryLink m_gatewayEnd{GATEWAY_ADDRESS, std::nullopt};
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
        time::SteadyClockDriver system;
        time::SteadyClockDriver logical;
        time::TimeManager time{system, logical};
        ASSERT_TRUE(time.init());
        // An end joined to nothing: the greetings of the node go nowhere.
        MemoryLink alone{FLIGHT_CONTROLLER_ADDRESS, GATEWAY_ADDRESS};
        const auto node =
            std::make_unique<Node>(time,
                                   alone,
                                   optionsOf(NodeType::FLIGHT_CONTROLLER,
                                             speedTestSends(NodeType::FLIGHT_CONTROLLER),
                                             speedTestSends(NodeType::GATEWAY),
                                             ALONE_PEER_WAIT_MS));
        ASSERT_TRUE(node->diag.init());

        const Clock::time_point start = Clock::now();
        const LinkSpeedTestResult result = node->test.run(&sleepMs);
        const std::int64_t elapsedMs = msSince(start);
        node->test.stop();

        EXPECT_FALSE(result.peerMet);
        EXPECT_FALSE(result.passed);
        EXPECT_LT(elapsedMs, LinkSpeedTest::IDLE_END_MS);
        const std::vector<std::string> lines = node->sink.lines();
        EXPECT_TRUE(endsWith(lines, "speed test: no peer"));
        EXPECT_TRUE(hasLine(lines, "transport: droppedCrc")); // the counters print all the same
        print("alone", lines);
    }

} // namespace
} // namespace quadrille::datalink
