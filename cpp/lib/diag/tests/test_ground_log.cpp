#include "capture_log_sink.hpp"
#include "datalink_fixture.hpp"
#include "manual_clock_driver.hpp"
#include "manual_datalink_driver.hpp"
#include "memory_link.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/abs_datalink_driver.hpp"
#include "datalink/services/abs_datalink_driver_listener.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/one_of_type_sender.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/constants/log_constants.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/ground_log_sink.hpp"
#include "diag/services/ground_log_writer.hpp"
#include "diag/services/log_receiver.hpp"
#include "diag/services/logger.hpp"
#include "log_line.pb.h"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <act_foundation/logger/logs_level.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <mutex>
#include <optional>
#include <ranges>
#include <string>
#include <thread>
#include <vector>

namespace quadrille::diag
{
namespace
{

    using std::chrono_literals::operator""s;

    /** @brief The display offset of the nodes: a time in 2025 */
    constexpr auto DISPLAY_OFFSET = std::chrono::duration_cast<time::Duration>(1765000000s);

    /**
     * @brief Long enough for a record kept by the drone to be in the file of the ground: the
     *        nodes hear each other, and a record the ground dropped, as it did not know the
     *        drone yet, comes again after RELIABLE_RETRY
     */
    constexpr time::Duration DELIVERED = datalink::ANNOUNCE_PERIOD + (2 * datalink::RELIABLE_RETRY);

    /** @brief The drone and the ground over a link in memory, the ground writing what it receives
     *         to a file and a console it captures */
    class GroundLogTest : public datalink::DatalinkFixture
    {
      protected:
        static constexpr std::size_t SLOTS = 64; ///< The lines the drone holds, unless a test says
        static constexpr std::size_t FEW_SLOTS = 4; ///< The lines the drone holds, in a small test

        void SetUp() override
        {
            DatalinkFixture::SetUp();
            m_time.setDisplayOffset(DISPLAY_OFFSET);
            m_receiver.emplace(m_ground.manager, m_writer, m_receiverBuffers.streams());
        }

        /** @brief Stop the managers while the owners of the watches and of the senders live */
        void TearDown() override
        {
            m_drone.manager.stop();
            m_ground.manager.stop();
            m_gateway.manager.stop();
        }

        /**
         * @brief Send the logs of the drone to the ground
         * @param storage The streams and the lines the drone holds until the ground acknowledges
         *                them
         */
        void addGroundSink(datalink::ReliableSenderStorage storage)
        {
            m_groundSink.emplace(m_time, m_drone.manager, storage);
            ASSERT_EQ(m_drone.diag.addSink(*m_groundSink), DiagManager::AddSinkResult::OK);
        }

        /** @brief Send the logs of the drone to the ground, the drone holding SLOTS lines */
        void addGroundSink()
        {
            addGroundSink(m_buffers.storage());
        }

        /**
         * @brief Get a sender of lines made by the test, from the drone, in place of its sink
         * @return The sender, which holds SLOTS lines
         */
        datalink::OneOfTypeSender<diag_LogLine> &craftedLines()
        {
            return m_craftedLines.emplace(m_drone.manager,
                                          datalink::NodeType::BACKEND,
                                          m_buffers.storage());
        }

        /** @brief Make the drone log only what a test writes, not what datalink does */
        void silenceDatalinkOfTheDrone()
        {
            Logger *logger = m_drone.diag.findLogger("datalink");
            ASSERT_NE(logger, nullptr);
            logger->setLevel(act::foundation::LogsLevel::ERR);
        }

        /** @brief Cut the link between the drone and the ground, both ways, or join it again */
        void setLinkDown(bool down)
        {
            m_drone.link().setDown(down);
            m_ground.link().setDown(down);
        }

        CaptureLogSink m_file;
        CaptureLogSink m_console;
        GroundLogWriter m_writer{m_time, "backend", GROUND_ID, m_file, m_console};
        datalink::ReliableReceiverBuffers<datalink::DatalinkFixture::NODES> m_receiverBuffers;
        std::optional<LogReceiver> m_receiver;
        datalink::ReliableSenderBuffers<1, SLOTS> m_buffers;        ///< The lines the drone holds
        datalink::ReliableSenderBuffers<1, FEW_SLOTS> m_fewBuffers; ///< A few lines
        std::optional<GroundLogSink> m_groundSink;
        std::optional<datalink::OneOfTypeSender<diag_LogLine>> m_craftedLines;
    };

    bool endsWith(const std::string &text, const std::string &end)
    {
        return text.ends_with(end);
    }

    /** @brief The lines of the file that end with a text */
    std::size_t countEndingWith(const std::vector<std::string> &lines, const std::string &end)
    {
        return static_cast<std::size_t>(
            std::ranges::count_if(lines,
                                  [&end](const std::string &line) { return line.ends_with(end); }));
    }

    TEST_F(GroundLogTest, ALineOfTheDroneReachesTheFileOfTheGround)
    {
        addGroundSink();
        silenceDatalinkOfTheDrone();
        m_drone.diag.rootLogger().info() << "hello";

        advance(DELIVERED);

        ASSERT_EQ(m_file.lines.size(), 1U);
        EXPECT_EQ(m_file.lines.front().rfind("1765000000.000000 flight-controller "
                                             "00000000000000d1 ",
                                             0),
                  0U);
        EXPECT_TRUE(endsWith(m_file.lines.front(), "hello\n"));
        EXPECT_EQ(m_console.lines, m_file.lines);
    }

    TEST_F(GroundLogTest, TheLinesLostToAFullBufferAreCountedInTheFile)
    {
        constexpr std::size_t LINES = 10;
        addGroundSink(m_fewBuffers.storage());
        silenceDatalinkOfTheDrone();

        // The ground is away: the drone holds 4 lines, and loses the others.
        setLinkDown(true);
        advance(datalink::ANNOUNCE_PERIOD);
        for (std::size_t i = 0; i < LINES; ++i)
        {
            m_drone.diag.rootLogger().info() << "line " << i;
        }

        // Back: the lines held are acknowledged, and the next line reports the count first.
        setLinkDown(false);
        advance(DELIVERED);
        m_drone.diag.rootLogger().info() << "after";
        advance(DELIVERED);

        ASSERT_EQ(m_file.lines.size(), FEW_SLOTS + 2);
        for (std::size_t i = 0; i < FEW_SLOTS; ++i)
        {
            EXPECT_EQ(countEndingWith(m_file.lines, "line " + std::to_string(i) + "\n"), 1U);
        }
        EXPECT_TRUE(endsWith(m_file.lines.at(FEW_SLOTS), "WARN diag: 6 log lines lost\n"));
        EXPECT_TRUE(endsWith(m_file.lines.back(), "after\n"));
    }

    /** @brief A driver whose lock is a real mutex, the thread being the one of the test */
    class MutexDatalinkDriver : public datalink::AbsDatalinkDriver
    {
      public:
        [[nodiscard]] StartResult start(datalink::AbsDatalinkDriverListener &listener) override
        {
            m_listener = &listener;
            return StartResult::OK;
        }

        void stop() override
        {
            m_listener = nullptr;
        }

        void wakeUp() override
        {
            m_pending = true;
        }

        void lock() override
        {
            m_mutex.lock();
        }

        void unlock() override
        {
            m_mutex.unlock();
        }

        /** @brief Run the work asked, in the calling thread; true when some was */
        bool runPending()
        {
            if (m_listener == nullptr || !m_pending.exchange(false))
            {
                return false;
            }
            m_listener->onWakeUp();
            return true;
        }

      private:
        datalink::AbsDatalinkDriverListener *m_listener{nullptr};
        std::atomic<bool> m_pending{false};
        std::mutex m_mutex;
    };

    /** @brief A line of log as a node could send it, whatever it holds */
    diag_LogLine craftedLine(std::int64_t systemTimeUs, const std::string &text)
    {
        diag_LogLine line = diag_LogLine_init_zero;
        line.system_time_us = systemTimeUs;
        std::ranges::copy(text, std::begin(line.text));
        return line;
    }

    TEST_F(GroundLogTest, ASystemTimeThatOverflowsTheDisplayTimeIsWrittenAsTheSystemTime)
    {
        const std::int64_t huge = std::numeric_limits<std::int64_t>::max();

        ASSERT_EQ(craftedLines().send(craftedLine(huge, "late\n")),
                  datalink::ReliableSendResult::OK);
        advance(DELIVERED);

        ASSERT_EQ(m_file.lines.size(), 1U);
        EXPECT_EQ(m_file.lines.back(),
                  "+9223372036854.775807 flight-controller 00000000000000d1 late\n");
    }

    /** @brief The text of a line of the file, after its prefix */
    std::string textOf(const std::string &fileLine)
    {
        const std::string prefixEnd = "00000000000000d1 ";
        return fileLine.substr(fileLine.find(prefixEnd) + prefixEnd.size());
    }

    /** @brief Whether a line of the file is one line: one end of line, at its end, no return */
    bool isOneLine(const std::string &fileLine)
    {
        return std::ranges::count(fileLine, '\n') == 1 && fileLine.ends_with('\n') &&
               std::ranges::count(fileLine, '\r') == 0;
    }

    TEST_F(GroundLogTest, AReceivedTextIsOneLineOfTheFile)
    {
        datalink::OneOfTypeSender<diag_LogLine> &lines = craftedLines();
        for (const std::string &text : {std::string{"no end of line"},
                                        std::string{"two\nlines\r\nin one\n"},
                                        std::string{"\n\n"},
                                        std::string(LINE_SIZE, 'x')})
        {
            ASSERT_EQ(lines.send(craftedLine(0, text)), datalink::ReliableSendResult::OK);
        }
        advance(DELIVERED);

        // The reliable delivery keeps no order: the texts are compared sorted.
        ASSERT_EQ(m_file.lines.size(), 4U);
        const auto received = m_file.lines | std::views::transform(textOf);
        std::vector<std::string> texts(received.begin(), received.end());
        std::ranges::sort(texts);
        std::vector<std::string> expected{"no end of line\n",
                                          "two lines  in one\n",
                                          " \n",
                                          std::string(LINE_SIZE - 1, 'x') + "\n"};
        std::ranges::sort(expected);
        EXPECT_EQ(texts, expected);
        EXPECT_TRUE(std::ranges::all_of(m_file.lines, isOneLine));
    }

    TEST_F(GroundLogTest, ALogOfDatalinkInItsThreadReachesTheGround)
    {
        addGroundSink();
        advance(DELIVERED);

        // The drone loses the ground: datalink logs it in its thread, and the line is held.
        setLinkDown(true);
        advance(2 * datalink::LOST_AFTER);
        setLinkDown(false);
        advance(DELIVERED);

        EXPECT_EQ(countEndingWith(m_file.lines, "node lost: backend 00000000000000b1\n"), 1U);
        EXPECT_EQ(countEndingWith(m_file.lines, "node appeared: backend 00000000000000b1\n"), 2U);
    }

    /** @brief The drone and the ground, the drone's lock being a real mutex */
    class ConcurrentGroundLogTest : public ::testing::Test
    {
      protected:
        static constexpr int ROUNDS = 20;
        static constexpr int WRITERS = 4;
        static constexpr std::size_t NODES = 8;
        static constexpr std::size_t NEIGHBOURS = 4;
        static constexpr std::size_t IN_FLIGHT = datalink::DatalinkFixture::IN_FLIGHT;
        static constexpr std::size_t GROUND_RECEIVERS = 8;
        static constexpr std::size_t KEPT = 64;
        static constexpr int OVERFLOW = 6;
        /** @brief Long enough for the ground to receive and acknowledge every kept line */
        static constexpr time::Duration DRAIN = std::chrono::seconds(3);

        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
            datalink::MemoryLink::Connect(m_droneLink, m_groundLink);
            ASSERT_TRUE(m_droneDiag.init());
            ASSERT_TRUE(m_groundDiag.init());
            ASSERT_TRUE(m_droneManager.init());
            ASSERT_TRUE(m_groundManager.init());
            m_receiver.emplace(m_groundManager, m_writer, m_receiverBuffers.streams());
            m_sink.emplace(m_time, m_droneManager, m_buffers.storage());
        }

        /** @brief Stop the managers while the owners of the watches and of the senders live */
        void TearDown() override
        {
            m_droneManager.stop();
            m_groundManager.stop();
        }

        /** @brief Run the work asked of both nodes, until none is asked */
        void settle()
        {
            bool ran = true;
            for (int round = 0; ran && round < datalink::DatalinkFixture::MAX_SETTLE_ROUNDS;
                 ++round)
            {
                ran = m_droneDriver.runPending();
                ran = m_groundDriver.runPending() || ran;
            }
        }

        /** @brief Move the system clock, settling the nodes after each step */
        void advance(time::Duration duration)
        {
            for (time::Duration elapsed{}; elapsed < duration; elapsed += datalink::TICK_PERIOD)
            {
                m_system.advance(datalink::TICK_PERIOD);
                settle();
            }
        }

        /** @brief Write a line at the same time from WRITERS threads, and wait for them */
        static void Burst(GroundLogSink &sink)
        {
            std::atomic<bool> go{false};
            std::vector<std::thread> writers;
            writers.reserve(WRITERS);
            for (int w = 0; w < WRITERS; ++w)
            {
                writers.emplace_back([&sink, &go] {
                    while (!go)
                    {
                        std::this_thread::yield();
                    }
                    sink.write("burst\n");
                });
            }
            go = true;
            for (std::thread &writer : writers)
            {
                writer.join();
            }
        }

        time::ManualClockDriver m_system;
        time::ManualClockDriver m_logical;
        time::TimeManager m_time{m_system, m_logical};
        CaptureLogSink m_droneLogs;
        DiagManager m_droneDiag{m_time, m_droneLogs};
        MutexDatalinkDriver m_droneDriver;
        datalink::MemoryLink m_droneLink{datalink::DatalinkFixture::DRONE_ADDRESS,
                                         datalink::DatalinkFixture::GROUND_ADDRESS};
        std::array<datalink::LinkConfig, 1> m_droneLinks{
            {{.link = &m_droneLink, .timing = datalink::DatalinkFixture::TIMING}}};
        datalink::DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, 0> m_droneBuffers;
        datalink::DatalinkManager m_droneManager{m_time,
                                                 m_droneDiag,
                                                 m_droneDriver,
                                                 m_droneLinks,
                                                 {.id = datalink::DatalinkFixture::DRONE_ID,
                                                  .type = datalink::NodeType::FLIGHT_CONTROLLER,
                                                  .start = 1},
                                                 m_droneBuffers.storage()};
        CaptureLogSink m_groundLogs;
        DiagManager m_groundDiag{m_time, m_groundLogs};
        datalink::ManualDatalinkDriver m_groundDriver;
        datalink::MemoryLink m_groundLink{datalink::DatalinkFixture::GROUND_ADDRESS, std::nullopt};
        std::array<datalink::LinkConfig, 1> m_groundLinks{
            {{.link = &m_groundLink, .timing = datalink::DatalinkFixture::TIMING}}};
        datalink::DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, GROUND_RECEIVERS>
            m_groundBuffers;
        datalink::DatalinkManager m_groundManager{m_time,
                                                  m_groundDiag,
                                                  m_groundDriver,
                                                  m_groundLinks,
                                                  {.id = datalink::DatalinkFixture::GROUND_ID,
                                                   .type = datalink::NodeType::BACKEND,
                                                   .start = 1},
                                                  m_groundBuffers.storage()};
        CaptureLogSink m_file;
        CaptureLogSink m_console;
        GroundLogWriter m_writer{
            m_time, "backend", datalink::DatalinkFixture::GROUND_ID, m_file, m_console};
        datalink::ReliableReceiverBuffers<NODES> m_receiverBuffers;
        std::optional<LogReceiver> m_receiver;
        datalink::ReliableSenderBuffers<1, KEPT> m_buffers;
        std::optional<GroundLogSink> m_sink;
    };

    TEST_F(ConcurrentGroundLogTest, EachLostLineIsReportedOnceWithConcurrentWriters)
    {
        if (!m_sink.has_value())
        {
            FAIL() << "no sink";
        }
        GroundLogSink &sink = *m_sink;
        for (int round = 0; round < ROUNDS; ++round)
        {
            // More lines than the slots hold, from one thread: OVERFLOW of them are lost
            for (std::size_t i = 0; i < KEPT + OVERFLOW; ++i)
            {
                sink.write("line\n");
            }
            advance(DRAIN);

            // The slots are free again: writers that start together all find a count to report
            Burst(sink);
            advance(DRAIN);
        }

        std::size_t lines = 0;
        std::size_t reported = 0;
        const std::string report = "WARN diag: ";
        for (const std::string &line : m_file.lines)
        {
            const std::string::size_type at = line.find(report);
            if (at == std::string::npos)
            {
                ++lines;
                continue;
            }
            const std::size_t count = std::stoul(line.substr(at + report.size()));
            EXPECT_LE(count, static_cast<std::size_t>(OVERFLOW));
            reported += count;
        }
        EXPECT_EQ(reported, static_cast<std::size_t>(ROUNDS * OVERFLOW));
        EXPECT_EQ(lines, static_cast<std::size_t>(ROUNDS) * (KEPT + WRITERS));
    }

} // namespace
} // namespace quadrille::diag
