#include "capture_log_sink.hpp"

#include "diag/constants/log_constants.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/log_stream.hpp"
#include "diag/services/logger.hpp"
#include "diag/services/null_log_stream.hpp"
#include "time/services/time_manager.hpp"

#include <act_foundation/logger/logs_level.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

namespace quadrille::diag
{
namespace
{

    using act::foundation::LogsLevel;
    using std::chrono_literals::operator""us;

    /** @brief Get the word at an index of a line, the words separated by one space */
    std::string word(const std::string &line, std::size_t index)
    {
        std::size_t start = 0;
        for (std::size_t i = 0; i < index; ++i)
        {
            start = line.find(' ', start) + 1;
        }
        return line.substr(start, line.find(' ', start) - start);
    }

    /** @brief Log "x" at a level */
    template <LogsLevel::Enum TLevel>
    void logAt(const Logger &logger)
    {
        logger.log<TLevel>() << "x";
    }

    class LogStreamTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
            ASSERT_TRUE(m_diag.init());
        }

        /** @brief Get the only line written */
        [[nodiscard]] const std::string &line() const
        {
            EXPECT_EQ(m_sink.lines.size(), 1U);
            return m_sink.lines.back();
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        time::TimeManager m_time;
        CaptureLogSink m_sink;
        DiagManager m_diag{{.system = m_system, .logical = m_logical}, m_time, m_sink};
        Logger m_baro{m_diag.createLogger("baro")};
        Logger m_i2c{m_baro.createSubLogger("i2c")};
    };

    TEST_F(LogStreamTest, ALineHoldsBothTimesTheLevelThePathAndTheText)
    {
        m_system.advance(12'345'678us);
        m_logical.advance(1'500'000us);

        m_i2c.warning() << "read failed";

        EXPECT_EQ(line(), "12.345678 1.500000 WARN baro.i2c: read failed\n");
    }

    TEST_F(LogStreamTest, TheRootWritesNoPath)
    {
        m_diag.rootLogger().info() << "started";

        EXPECT_EQ(line(), "0.000000 0.000000 INFO started\n");
    }

    TEST_F(LogStreamTest, EachLevelHasItsName)
    {
        m_diag.rootLogger().setLevel(LogsLevel::TRACE);
        logAt<LogsLevel::TRACE>(m_baro);
        logAt<LogsLevel::DEBG>(m_baro);
        logAt<LogsLevel::INFO>(m_baro);
        logAt<LogsLevel::WARNING>(m_baro);
        logAt<LogsLevel::ERR>(m_baro);
        logAt<LogsLevel::FATAL>(m_baro);

        // The levels stripped at compile time write no line.
        const std::vector<std::string> names{"TRACE", "DEBUG", "INFO", "WARN", "ERROR", "FATAL"};
        const std::vector<std::string> expected(names.begin() + MIN_LEVEL, names.end());
        std::vector<std::string> written;
        written.reserve(m_sink.lines.size());
        for (const std::string &each : m_sink.lines)
        {
            written.push_back(word(each, 2));
        }
        EXPECT_EQ(written, expected);
    }

    TEST_F(LogStreamTest, LargeTimesKeepTheirSixDecimals)
    {
        m_system.advance(123'456'789'000'001us);

        m_baro.info() << "x";

        EXPECT_EQ(word(line(), 0), "123456789.000001");
    }

    TEST_F(LogStreamTest, TextsAreAppendedInOrder)
    {
        m_baro.info() << "a" << std::string_view{"bc"};

        EXPECT_TRUE(line().ends_with(": abc\n"));
    }

    TEST_F(LogStreamTest, ANullTextWritesNull)
    {
        m_baro.info() << static_cast<const char *>(nullptr);

        EXPECT_TRUE(line().ends_with(": (null)\n"));
    }

    /** @brief The size of the prefix of a line of m_baro, at the current times */
    class LogStreamCutTest : public LogStreamTest
    {
      protected:
        [[nodiscard]] std::size_t prefixSize()
        {
            m_baro.info() << "";
            const std::size_t size = m_sink.lines.back().size() - 1;
            m_sink.lines.clear();
            return size;
        }
    };

    TEST_F(LogStreamCutTest, ALineThatFitsIsNotCut)
    {
        const std::string text(LINE_SIZE - 1 - prefixSize(), 'x');

        m_baro.info() << text;

        EXPECT_EQ(line().size(), LINE_SIZE);
        EXPECT_TRUE(line().ends_with("x\n"));
    }

    TEST_F(LogStreamCutTest, ALineTooLongIsCutAndMarked)
    {
        const std::string text(LINE_SIZE - prefixSize(), 'x');

        m_baro.info() << text;

        EXPECT_EQ(line().size(), LINE_SIZE);
        EXPECT_TRUE(line().ends_with("x~\n"));
    }

    TEST_F(LogStreamCutTest, ALineMuchTooLongStaysInItsBuffer)
    {
        const std::string text(3 * LINE_SIZE, 'x');

        m_baro.info() << text << text;

        EXPECT_EQ(line().size(), LINE_SIZE);
        EXPECT_TRUE(line().ends_with("x~\n"));
    }

    /** @brief Log values through m_baro, and read back their text */
    class LogStreamNumberTest : public LogStreamTest
    {
      protected:
        /** @brief Log a value; @return Its text in the line */
        template <typename T>
        [[nodiscard]] std::string written(const T &value)
        {
            m_sink.lines.clear();
            m_baro.info() << value;
            const std::string &each = line();
            const std::size_t start = each.find(": ") + 2;
            return each.substr(start, each.size() - 1 - start);
        }
    };

    TEST_F(LogStreamNumberTest, AnIntegerIsWrittenInDecimal)
    {
        EXPECT_EQ(written(0), "0");
        EXPECT_EQ(written(-42), "-42");
        EXPECT_EQ(written(std::int8_t{-128}), "-128");
        EXPECT_EQ(written(std::uint8_t{255}), "255");
        EXPECT_EQ(written(std::numeric_limits<std::int64_t>::min()), "-9223372036854775808");
        EXPECT_EQ(written(std::numeric_limits<std::uint64_t>::max()), "18446744073709551615");
    }

    TEST_F(LogStreamNumberTest, ABoolIsWrittenAsAWord)
    {
        EXPECT_EQ(written(true), "true");
        EXPECT_EQ(written(false), "false");
    }

    TEST_F(LogStreamNumberTest, ACharIsWrittenAsItself)
    {
        EXPECT_EQ(written('x'), "x");
    }

    TEST_F(LogStreamNumberTest, AFloatHasThreeDecimals)
    {
        EXPECT_EQ(written(0.0), "0.000");
        EXPECT_EQ(written(1.5), "1.500");
        EXPECT_EQ(written(-2.25), "-2.250");
        EXPECT_EQ(written(3.25F), "3.250");
        EXPECT_EQ(written(123456.789F), "123456.789");
    }

    TEST_F(LogStreamNumberTest, AFloatIsRounded)
    {
        EXPECT_EQ(written(2.0004), "2.000");
        EXPECT_EQ(written(2.0006), "2.001");
        EXPECT_EQ(written(9.9996), "10.000");
    }

    TEST_F(LogStreamNumberTest, ANegativeFloatThatRoundsToZeroHasNoSign)
    {
        EXPECT_EQ(written(-0.0001), "0.000");
    }

    TEST_F(LogStreamNumberTest, NotANumberAndTheInfinitiesAreWords)
    {
        EXPECT_EQ(written(std::numeric_limits<double>::quiet_NaN()), "nan");
        EXPECT_EQ(written(std::numeric_limits<double>::infinity()), "inf");
        EXPECT_EQ(written(-std::numeric_limits<double>::infinity()), "-inf");
    }

    TEST_F(LogStreamNumberTest, AFloatTooLargeSaysSo)
    {
        EXPECT_EQ(written(1e15), ">=1e15");
        EXPECT_EQ(written(-1e15), "<=-1e15");
    }

    /** @brief A type with no operator<< */
    struct Unwritable
    {
    };

    /** @brief A value of T can be written to a stream of type TStream */
    template <typename TStream, typename T>
    concept Writable = requires(TStream &stream, const T &value) { stream << value; };

    TEST(LogStreamTypeTest, OnlyTheTypesALogWritesCompile)
    {
        static_assert(!Writable<LogStream, int *>, "a pointer is not written as a bool");
        static_assert(!Writable<LogStream, Unwritable>);
        static_assert(Writable<LogStream, bool>);
        static_assert(Writable<LogStream, const char *>);
    }

    TEST(LogStreamTypeTest, AStrippedLogTakesTheSameTypes)
    {
        static_assert(!Writable<NullLogStream, int *>);
        static_assert(!Writable<NullLogStream, Unwritable>);
        static_assert(Writable<NullLogStream, int>);
        static_assert(Writable<NullLogStream, const char *>);
    }

    TEST_F(LogStreamTest, OneLogIsOneWrite)
    {
        m_baro.info() << "a" << "b" << "c";

        EXPECT_EQ(m_sink.lines.size(), 1U);
    }

} // namespace
} // namespace quadrille::diag
