#include "capture_log_sink.hpp"

#include "diag/services/abs_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"

#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <string>

namespace quadrille::diag
{
namespace
{

    class AddedSinksTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        time::TimeManager m_time;
        CaptureLogSink m_sink;
        DiagManager m_diag{{.system = m_system, .logical = m_logical}, m_time, m_sink};
        CaptureLogSink m_first;
        CaptureLogSink m_second;
        CaptureLogSink m_third;
    };

    TEST_F(AddedSinksTest, AnAddedSinkGetsTheLinesWrittenAfter)
    {
        ASSERT_TRUE(m_diag.init());
        m_diag.rootLogger().info() << "before";

        ASSERT_EQ(m_diag.addSink(m_first), DiagManager::AddSinkResult::OK);
        m_diag.rootLogger().info() << "after";

        ASSERT_EQ(m_sink.lines.size(), 2U);
        ASSERT_EQ(m_first.lines.size(), 1U);
        EXPECT_EQ(m_first.lines.front(), m_sink.lines.back());
        EXPECT_NE(m_first.lines.front().find("after"), std::string::npos);
    }

    TEST_F(AddedSinksTest, EveryAddedSinkGetsTheLine)
    {
        ASSERT_TRUE(m_diag.init());
        ASSERT_EQ(m_diag.addSink(m_first), DiagManager::AddSinkResult::OK);
        ASSERT_EQ(m_diag.addSink(m_second), DiagManager::AddSinkResult::OK);

        m_diag.rootLogger().info() << "x";

        EXPECT_EQ(m_first.lines, m_sink.lines);
        EXPECT_EQ(m_second.lines, m_sink.lines);
    }

    TEST_F(AddedSinksTest, AddSinkFailsWhenNoPlaceIsLeft)
    {
        ASSERT_TRUE(m_diag.init());
        ASSERT_EQ(m_diag.addSink(m_first), DiagManager::AddSinkResult::OK);
        ASSERT_EQ(m_diag.addSink(m_second), DiagManager::AddSinkResult::OK);

        EXPECT_EQ(m_diag.addSink(m_third), DiagManager::AddSinkResult::NO_PLACE);

        m_diag.rootLogger().info() << "x";
        EXPECT_TRUE(m_third.lines.empty());
    }

    TEST_F(AddedSinksTest, AddSinkFailsWhenTheSinkDoesNotStart)
    {
        ASSERT_TRUE(m_diag.init());
        m_first.startResult = AbsLogSink::StartResult::NO_OUTPUT;

        EXPECT_EQ(m_diag.addSink(m_first), DiagManager::AddSinkResult::NOT_STARTED);

        m_diag.rootLogger().info() << "x";
        EXPECT_TRUE(m_first.lines.empty());
    }

    TEST_F(AddedSinksTest, AddSinkFailsBeforeTheManagerStarts)
    {
        EXPECT_EQ(m_diag.addSink(m_first), DiagManager::AddSinkResult::NOT_STARTED);
    }

} // namespace
} // namespace quadrille::diag
