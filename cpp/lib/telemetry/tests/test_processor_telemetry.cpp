#include "recording_telemetry.hpp"

#include "capture_log_sink.hpp"

#include "diag/services/diag_manager.hpp"
#include "telemetry/services/processor_telemetry.hpp"
#include "telemetry/services/telemetry_group.hpp"

#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the counters
    // and the shares of the cases are the data of the tests

    constexpr std::string_view PATH = "processor";
    constexpr std::array<const char *, 3> TASKS{"loop", "radio", "idle"};
    using Counters = std::array<std::uint32_t, TASKS.size()>;

    /** @brief The precision of a share read back, a count */
    constexpr float NEAR = 0.01F;

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class ProcessorTelemetryTest : public ::testing::Test
    {
      protected:
        /** @brief Publish the counters, 100 ms after those before */
        void publish(std::uint32_t now, const Counters &runTimes)
        {
            m_time += std::chrono::milliseconds{100};
            m_processor.publish(m_time, now, runTimes);
        }

        /** @brief Check how many samples came, and the shares of the last one */
        void expectLast(std::size_t samples, const std::vector<float> &shares)
        {
            const std::vector<PublishedSample> published = m_telemetry.samplesOf(PATH);
            ASSERT_EQ(published.size(), samples);
            EXPECT_EQ(published.back().time, m_time);
            ASSERT_EQ(published.back().values.size(), shares.size());
            for (std::size_t i = 0; i < shares.size(); ++i)
            {
                EXPECT_NEAR(published.back().values[i], shares[i], NEAR) << i;
            }
        }

        act::timer::ManualTimerManager m_clock;
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{{.system = m_clock, .logical = m_clock}, m_sink};
        RecordingTelemetry m_telemetry{m_diag};
        ProcessorTelemetry m_processor{m_telemetry.root(), TASKS};
        act::os::Clock::time_point m_time;
    };

    TEST_F(ProcessorTelemetryTest, MakesAChannelPerTask)
    {
        const TelemetryGroup *group = m_telemetry.group(PATH);
        ASSERT_NE(group, nullptr);
        EXPECT_EQ(group->naturalHz(), ProcessorTelemetry::NATURAL_HZ);
        ASSERT_EQ(group->channels().size(), TASKS.size());
        for (std::size_t i = 0; i < TASKS.size(); ++i)
        {
            EXPECT_STREQ(group->channels()[i].name, TASKS.at(i));
            EXPECT_STREQ(group->channels()[i].unit, "%");
        }
    }

    TEST_F(ProcessorTelemetryTest, FollowsMaxTasksAtMost)
    {
        diag::DiagManager diag{{.system = m_clock, .logical = m_clock}, m_sink};
        RecordingTelemetry telemetry{diag};
        constexpr std::array<const char *, ProcessorTelemetry::MAX_TASKS + 1>
            TOO_MANY{"a", "b", "c", "d", "e", "f", "g", "h", "i", "j", "k", "l", "m"};
        const ProcessorTelemetry processor{telemetry.root(), TOO_MANY};

        const TelemetryGroup *group = telemetry.group(PATH);
        ASSERT_NE(group, nullptr);
        EXPECT_EQ(group->channels().size(), ProcessorTelemetry::MAX_TASKS);
    }

    TEST_F(ProcessorTelemetryTest, PublishesTheSharesSinceTheSampleBefore)
    {
        m_telemetry.turnOn();
        publish(1'000, {100, 200, 700});
        EXPECT_TRUE(m_telemetry.samplesOf(PATH).empty());

        publish(2'000, {350, 200, 1'450});
        expectLast(1, {25.0F, 0.0F, 75.0F});
        publish(2'500, {360, 690, 1'450});
        expectLast(2, {2.0F, 98.0F, 0.0F});
    }

    TEST_F(ProcessorTelemetryTest, TheCountersMayWrap)
    {
        m_telemetry.turnOn();
        publish(0xFFFF'FF00U, {0xFFFF'FFF0U, 0, 0});

        publish(0x100U, {0x70U, 0x180U, 0});
        expectLast(1, {25.0F, 75.0F, 0.0F});
    }

    TEST_F(ProcessorTelemetryTest, AGroupTurnedOnDoesNotCountWhatRanWhileItWasOff)
    {
        publish(1'000, {1'000, 0, 0});
        publish(2'000, {2'000, 0, 0});
        m_telemetry.turnOn();

        publish(3'000, {2'000, 500, 500});
        expectLast(1, {0.0F, 50.0F, 50.0F});
    }

    TEST_F(ProcessorTelemetryTest, ACounterThatDoesNotMoveGivesNoShare)
    {
        m_telemetry.turnOn();
        publish(1'000, {0, 0, 0});
        publish(1'000, {0, 0, 0});
        EXPECT_TRUE(m_telemetry.samplesOf(PATH).empty());
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
