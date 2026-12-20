#include "capture_log_sink.hpp"

#include "diag/constants/log_constants.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/services/null_log_stream.hpp"
#include "time/services/time_manager.hpp"

#include <act_foundation/logger/logs_level.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <type_traits>
#include <utility>

namespace quadrille::diag
{
namespace
{

    using act::foundation::LogsLevel;

    class LoggerTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
            ASSERT_TRUE(m_diag.init());
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        time::TimeManager m_time;
        CaptureLogSink m_sink;
        DiagManager m_diag{{.system = m_system, .logical = m_logical}, m_time, m_sink};
        Logger m_baro{m_diag.createLogger("baro")};
        Logger m_i2c{m_baro.createSubLogger("i2c")};
    };

    TEST_F(LoggerTest, TheRootStartsAtTheMinimumLevel)
    {
        EXPECT_EQ(m_diag.rootLogger().level(), MIN_LEVEL);
    }

    TEST_F(LoggerTest, ASubLoggerFollowsItsParentAtTheTimeOfTheLog)
    {
        m_baro.setLevel(LogsLevel::ERR);
        EXPECT_EQ(m_i2c.level(), LogsLevel::ERR);

        m_baro.setLevel(LogsLevel::TRACE);
        EXPECT_EQ(m_i2c.level(), LogsLevel::TRACE);
    }

    TEST_F(LoggerTest, AnOwnLevelWinsOverTheParent)
    {
        m_i2c.setLevel(LogsLevel::DEBG);
        m_baro.setLevel(LogsLevel::ERR);

        EXPECT_EQ(m_i2c.level(), LogsLevel::DEBG);
    }

    TEST_F(LoggerTest, FollowParentDropsTheOwnLevel)
    {
        m_i2c.setLevel(LogsLevel::DEBG);
        m_baro.setLevel(LogsLevel::ERR);

        m_i2c.followParent();

        EXPECT_EQ(m_i2c.level(), LogsLevel::ERR);
    }

    TEST_F(LoggerTest, TheRootKeepsItsLevelOnFollowParent)
    {
        Logger &root = m_diag.rootLogger();
        root.setLevel(LogsLevel::WARNING);

        root.followParent();

        EXPECT_EQ(root.level(), LogsLevel::WARNING);
    }

    TEST_F(LoggerTest, ALogBelowTheLevelInForceWritesNothing)
    {
        m_baro.setLevel(LogsLevel::WARNING);

        m_baro.info() << "x";
        EXPECT_TRUE(m_sink.lines.empty());

        m_baro.error() << "y";
        EXPECT_EQ(m_sink.lines.size(), 1U);
    }

    TEST_F(LoggerTest, NoneWritesNothing)
    {
        m_baro.setLevel(LogsLevel::NONE);

        m_baro.fatal() << "x";

        EXPECT_TRUE(m_sink.lines.empty());
    }

    TEST_F(LoggerTest, TheManagerFindsEachLoggerByItsPath)
    {
        EXPECT_EQ(m_diag.findLogger("baro.i2c"), &m_i2c);
        EXPECT_EQ(m_diag.findLogger("baro"), &m_baro);
        EXPECT_EQ(m_diag.findLogger(""), &m_diag.rootLogger());
        EXPECT_EQ(m_diag.findLogger("gps"), nullptr);
        EXPECT_EQ(m_diag.findLogger("baro.i2"), nullptr);
        EXPECT_EQ(m_diag.findLogger("baro.i2c.x"), nullptr);
        EXPECT_EQ(m_diag.findLogger("i2c"), nullptr);
    }

    TEST_F(LoggerTest, ADestroyedLoggerIsForgotten)
    {
        {
            const Logger gps{m_diag.createLogger("gps")};
            ASSERT_EQ(m_diag.findLogger("gps"), &gps);
        }

        EXPECT_EQ(m_diag.findLogger("gps"), nullptr);
        EXPECT_EQ(m_diag.findLogger("baro.i2c"), &m_i2c);
    }

    /** @brief Check that a level is stripped exactly when it is below the minimum compiled */
    template <LogsLevel::Enum TLevel>
    constexpr bool isStrippedBelowTheMinimum()
    {
        using Stream = decltype(std::declval<const Logger &>().log<TLevel>());
        return std::is_same_v<Stream, NullLogStream> == (TLevel < MIN_LEVEL);
    }

    TEST(LoggerStripTest, TheLevelsBelowTheMinimumAreStripped)
    {
        static_assert(isStrippedBelowTheMinimum<LogsLevel::TRACE>());
        static_assert(isStrippedBelowTheMinimum<LogsLevel::DEBG>());
        static_assert(isStrippedBelowTheMinimum<LogsLevel::INFO>());
        static_assert(isStrippedBelowTheMinimum<LogsLevel::WARNING>());
        static_assert(isStrippedBelowTheMinimum<LogsLevel::ERR>());
        static_assert(isStrippedBelowTheMinimum<LogsLevel::FATAL>());
    }

    TEST(DiagManagerTest, InitFailsWhenTheSinkDoesNotStart)
    {
        act::timer::ManualTimerManager system;
        act::timer::ManualTimerManager logical;
        time::TimeManager time;
        CaptureLogSink sink;
        sink.startResult = AbsLogSink::StartResult::NO_OUTPUT;
        DiagManager diag{{.system = system, .logical = logical}, time, sink};

        EXPECT_FALSE(diag.init());
    }

    TEST(DiagManagerTest, NothingIsWrittenBeforeInit)
    {
        act::timer::ManualTimerManager system;
        act::timer::ManualTimerManager logical;
        time::TimeManager time;
        CaptureLogSink sink;
        DiagManager diag{{.system = system, .logical = logical}, time, sink};

        diag.rootLogger().fatal() << "x";

        EXPECT_TRUE(sink.lines.empty());
    }

} // namespace
} // namespace quadrille::diag
