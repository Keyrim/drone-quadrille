#include "capture_log_sink.hpp"

#include "diag/constants/log_constants.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "diag/services/ground_log_writer.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace quadrille::diag
{
namespace
{

    using std::chrono_literals::operator""s;
    using std::chrono_literals::operator""us;

    constexpr std::uint64_t SELF_ID = 0xb1;
    constexpr std::uint64_t LONG_TYPE_ID = 0xd1;
    constexpr std::uint64_t OTHER_ID = 0xdeadbeef12345678ULL;

    class GroundLogWriterTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
            m_system.advance(1'500'000us);
            m_time.setDisplayOffset(1765000000s);
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        time::TimeManager m_time;
        CaptureLogSink m_file;
        CaptureLogSink m_console;
        GroundLogWriter m_writer{{.system = m_system, .logical = m_logical},
                                 m_time,
                                 "backend",
                                 SELF_ID,
                                 m_file,
                                 m_console};
    };

    TEST_F(GroundLogWriterTest, StartsTheFile)
    {
        m_file.startResult = AbsLogSink::StartResult::NO_OUTPUT;

        EXPECT_EQ(m_writer.start(), AbsLogSink::StartResult::NO_OUTPUT);
    }

    TEST_F(GroundLogWriterTest, PrefixesItsOwnLinesWithDisplayTimeTypeAndId)
    {
        m_writer.write("1.500000 0.000000 INFO: started\n");

        EXPECT_EQ(
            m_file.lines,
            std::vector<std::string>{
                "1765000001.500000 backend 00000000000000b1 1.500000 0.000000 INFO: started\n"});
        EXPECT_TRUE(m_console.lines.empty());
    }

    TEST_F(GroundLogWriterTest, PrefixesAReceivedLineAndWritesItToBoth)
    {
        const time::DisplayTime displayTime{act::os::Clock::duration{1765000002s} + 250'000us};

        m_writer.writeReceived("flight",
                               OTHER_ID,
                               displayTime,
                               2'250'000us,
                               "2.250000 2.250000 WARN: low\n");

        const std::vector<std::string> expected{
            "1765000002.250000 flight deadbeef12345678 2.250000 2.250000 WARN: low\n"};
        EXPECT_EQ(m_file.lines, expected);
        EXPECT_EQ(m_console.lines, expected);
    }

    TEST_F(GroundLogWriterTest, WritesPlusAndTheSystemTimeWithNoDisplayTime)
    {
        m_writer.writeReceived("flight", 0x1, std::nullopt, 1'500'000us, "x\n");

        EXPECT_EQ(m_file.lines, std::vector<std::string>{"+1.500000 flight 0000000000000001 x\n"});
        EXPECT_EQ(m_console.lines, m_file.lines);
    }

    TEST_F(GroundLogWriterTest, KeepsTheWholeNameOfTheLongestType)
    {
        m_writer.writeReceived("flight-controller", LONG_TYPE_ID, std::nullopt, 1'500'000us, "x\n");

        EXPECT_EQ(m_file.lines,
                  std::vector<std::string>{"+1.500000 flight-controller 00000000000000d1 x\n"});
    }

    TEST_F(GroundLogWriterTest, CutsALineLongerThanLineSizeAndATypeLongerThanMaxTypeSize)
    {
        const std::string longType(GroundLogWriter::MAX_TYPE_SIZE + 6, 't');
        const std::string longLine(LINE_SIZE + 100, 'a');

        m_writer.writeReceived(longType, 0x1, std::nullopt, 1'500'000us, longLine);

        const std::string prefix =
            "+1.500000 " + std::string(GroundLogWriter::MAX_TYPE_SIZE, 't') + " 0000000000000001 ";
        ASSERT_EQ(m_file.lines.size(), 1U);
        EXPECT_EQ(m_file.lines.front(), prefix + std::string(LINE_SIZE, 'a'));
        EXPECT_EQ(m_console.lines, m_file.lines);
    }

    TEST_F(GroundLogWriterTest, WritesANegativeDisplayTime)
    {
        m_writer.writeReceived("n", 0x1, time::DisplayTime{-1'500'000us}, 0us, "x\n");

        EXPECT_EQ(m_file.lines, std::vector<std::string>{"-1.500000 n 0000000000000001 x\n"});
    }

    TEST_F(GroundLogWriterTest, WritesAZeroDisplayTime)
    {
        m_writer.writeReceived("n", 0x1, time::DisplayTime{0us}, 0us, "x\n");

        EXPECT_EQ(m_file.lines, std::vector<std::string>{"0.000000 n 0000000000000001 x\n"});
    }

    TEST_F(GroundLogWriterTest, WritesTheLargestDisplayTime)
    {
        const time::DisplayTime largest{
            act::os::Clock::duration{std::numeric_limits<std::int64_t>::max()}};

        m_writer.writeReceived("n", 0x1, largest, 0us, "x\n");

        EXPECT_EQ(m_file.lines,
                  std::vector<std::string>{"9223372036854.775807 n 0000000000000001 x\n"});
    }

    TEST_F(GroundLogWriterTest, WritesPlusAndTheSmallestSystemTimeWithNoDisplayTime)
    {
        const act::os::Clock::duration smallest{std::numeric_limits<std::int64_t>::min()};

        m_writer.writeReceived("n", 0x1, std::nullopt, smallest, "x\n");

        EXPECT_EQ(m_file.lines,
                  std::vector<std::string>{"+-9223372036854.775808 n 0000000000000001 x\n"});
    }

} // namespace
} // namespace quadrille::diag
