#include "load_groups.hpp"
#include "recording_telemetry.hpp"

#include "capture_log_sink.hpp"

#include "diag/services/diag_manager.hpp"

#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    /** @brief The time of a cycle of the load */
    act::os::Clock::time_point atCycle(std::int64_t ms)
    {
        return act::os::Clock::time_point{std::chrono::milliseconds{ms}};
    }

    /** @brief The groups of the load in a tree whose samples are kept */
    class LoadGroupsTest : public ::testing::Test
    {
      protected:
        /** @brief Check the only sample of the group `a` against the counts of its time */
        void expectOneSampleOf(std::int64_t ms)
        {
            const std::vector<PublishedSample> samples = m_telemetry.samplesOf("load.a");
            ASSERT_EQ(samples.size(), 1U);
            EXPECT_EQ(samples.front().time, atCycle(ms));
            const std::int64_t timeUs =
                std::chrono::microseconds{std::chrono::milliseconds{ms}}.count();
            for (std::size_t channel = 0; channel < LoadGroups::CHANNELS; ++channel)
            {
                EXPECT_FLOAT_EQ(samples.front().values.at(channel),
                                static_cast<float>(loadCount(0, channel, timeUs)) *
                                    LoadGroups::CHANNEL_SPECS.front().scale);
            }
        }

        act::timer::ManualTimerManager m_clock;
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{{.system = m_clock, .logical = m_clock}, m_sink};
        RecordingTelemetry m_telemetry{m_diag};
        LoadGroups m_load{m_telemetry.root()};
    };

    TEST_F(LoadGroupsTest, PublishesTheCountsOfTheCyclePrepared)
    {
        constexpr std::int64_t CYCLE_MS = 1234;
        m_telemetry.turnOn();
        m_load.prepare(atCycle(CYCLE_MS));
        m_load.publishPrepared();
        expectOneSampleOf(CYCLE_MS);
    }

    TEST_F(LoadGroupsTest, AGroupTurnedOnAfterPrepareWaitsForTheNextCycle)
    {
        constexpr std::int64_t CYCLE_MS = 1234;
        m_load.prepare(atCycle(CYCLE_MS));
        m_telemetry.turnOn();
        m_load.publishPrepared();
        EXPECT_TRUE(m_telemetry.samplesOf("load.a").empty());

        m_load.prepare(atCycle(CYCLE_MS + 1));
        m_load.publishPrepared();
        expectOneSampleOf(CYCLE_MS + 1);
    }

} // namespace
} // namespace quadrille::telemetry
