#include "answering_esc.hpp"
#include "capture_log_sink.hpp"
#include "fake_esc_backend.hpp"
#include "fake_uart_port.hpp"
#include "recording_telemetry.hpp"

#include "diag/services/diag_manager.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/services/esc_manager.hpp"
#include "esc/services/esc_report_line.hpp"
#include "esc/utilities/esc_answer_decoder.hpp"
#include "power/services/power_manager.hpp"
#include "power/types/power_event.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/manual_active_object.hpp>
#include <act_timer/manual_timer_manager.hpp>
#include <act_timer/timer.hpp>

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

namespace quadrille::power
{
namespace
{

    using std::chrono::milliseconds;

    /** @brief The times of the spec: pinned here, not read from the constants */
    constexpr milliseconds STEP{25};
    constexpr milliseconds BOOT{5000};
    constexpr milliseconds JUST_BEFORE_BOOT_END{4975};
    constexpr milliseconds ROUND{100};
    constexpr milliseconds TEN_ROUNDS_AFTER_BOOT{975};
    constexpr milliseconds JUST_BEFORE_LOSS{900};
    constexpr milliseconds PAST_LOSS{300};
    constexpr milliseconds JUST_BEFORE_NO_ANSWER{9900};
    constexpr milliseconds REST_OF_HALF_A_MINUTE{20100};
    constexpr int NATURAL_HZ = 10;
    constexpr float SCALE{0.01F};

    /** @brief Long enough for the voltage to be measured */
    constexpr milliseconds MEASURED{6000};

    constexpr milliseconds SECOND{1000};
    constexpr milliseconds TWO_SECONDS{2000};
    constexpr milliseconds SEVEN_SECONDS{7000};
    constexpr milliseconds TEN_SECONDS{10000};
    constexpr milliseconds HALF_A_MINUTE{30000};

    /** @brief The samples of ten seconds, one a round */
    constexpr std::size_t SAMPLES_IN_TEN_SECONDS{100};

    /** @brief A voltage for each output, which tell the mean from any one of them, in V */
    constexpr std::array<float, esc::ESC_OUTPUTS> VOLTAGES{16.0F, 16.25F, 16.5F, 16.75F};

    /** @brief The mean of the four, in V */
    constexpr float MEAN{16.375F};

    /** @brief The mean of the first three, the only ones asked by the end of the first round */
    constexpr float MEAN_OF_THE_FIRST_ROUND{16.25F};

    /** @brief The mean of the four but the third, in V */
    constexpr float MEAN_WITHOUT_THE_THIRD{16.333F};

    /** @brief How far the logical clock is ahead of the system clock, where they differ */
    constexpr milliseconds AHEAD{1000000};

    /** @brief From the start to the end of the first round */
    constexpr milliseconds FIRST_ROUND_END{5075};

    /** @brief A number that no start of the timer has reached */
    constexpr act::timer::Timer::StartId ANOTHER_START{1000};

    /** @brief The temperature the ESC answers, in degC */
    constexpr float TEMPERATURE{30.0F};

    /** @brief The group of the voltage */
    constexpr std::string_view BATTERY = "power.battery";

    /** @brief The voltage the ESC answers, in V */
    constexpr float VOLTAGE{16.5F};

    /** @brief The bytes of an answer that gives a voltage */
    std::vector<std::uint8_t> answerAt(float voltage)
    {
        return esc::answerOf({.temperature = TEMPERATURE, .voltage = voltage});
    }

    /** @brief Check that each sample, from an index on, holds a voltage, one round after the one
     *         before */
    void expectEachRound(const std::vector<telemetry::PublishedSample> &published,
                         std::size_t from,
                         float voltage)
    {
        for (std::size_t i = from; i < published.size(); ++i)
        {
            SCOPED_TRACE(i);
            ASSERT_EQ(published[i].values.size(), 1U);
            EXPECT_NEAR(published[i].values[0], voltage, SCALE);
            if (i > 0)
            {
                EXPECT_EQ(published[i].time - published[i - 1].time, ROUND);
            }
        }
    }

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class PowerManagerTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_esc.init());
            answerAll(VOLTAGE);
            // The program starts the object, once init() succeeded; here, nothing runs before
            // runUntilIdle().
            m_events.start(m_manager);
            m_telemetry.turnOn();
        }

        /** @brief Start the manager, and take its start */
        void start()
        {
            ASSERT_TRUE(m_manager.init());
            m_events.runUntilIdle();
        }

        /** @brief Let both clocks run, and take what the timer posted at each step */
        void runFor(milliseconds duration)
        {
            for (milliseconds done{0}; done < duration; done += STEP)
            {
                m_system.advance(STEP);
                m_logical.advance(STEP);
                m_events.runUntilIdle();
            }
        }

        /** @brief The four outputs answer a voltage */
        void answerAll(float voltage)
        {
            m_answering.answers.fill(answerAt(voltage));
        }

        /** @brief Each output answers a voltage of its own */
        void answerEach()
        {
            for (std::size_t output = 0; output < VOLTAGES.size(); ++output)
            {
                m_answering.answers.at(output) = answerAt(VOLTAGES.at(output));
            }
        }

        /** @brief No output answers any more */
        void answerNone()
        {
            m_answering.answers.fill({});
        }

        /** @brief Start, and measure for a while */
        void measuring()
        {
            start();
            runFor(MEASURED);
            ASSERT_EQ(m_sink.linesWith({"measuring"}), 1U);
        }

        /** @return The samples of the voltage published so far */
        std::vector<telemetry::PublishedSample> samples()
        {
            return m_telemetry.samplesOf(BATTERY);
        }

        /** @brief The third output answers these bytes while measuring: one line, with this reason
         *         and this output */
        void expectDropLogged(const std::vector<std::uint8_t> &bytes, std::string_view reason)
        {
            measuring();
            m_answering.answers[2] = bytes;

            runFor(SECOND);

            EXPECT_EQ(m_sink.linesWith({"answer dropped"}), 1U);
            EXPECT_EQ(m_sink.linesWith({"WARN", "answer dropped", reason, ", output 3;"}), 1U);
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        time::Clocks m_clocks{.system = m_system, .logical = m_logical};
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{m_clocks, m_sink};
        act::ao::ManualActiveObject<PowerEvent> m_events{PowerManager::QUEUE_CAPACITY};
        std::array<std::uint8_t, esc::EscReportLine::RECEIVE_RING_SIZE> m_ring{};
        uart::FakeUartPort m_port{m_ring};
        esc::AnsweringEsc m_answering{m_port};
        esc::EscReportLine m_line{m_port, m_answering};
        esc::FakeEscBackend m_backend;
        esc::EscManager m_esc{m_diag, m_backend, m_line};
        telemetry::RecordingTelemetry m_telemetry{m_diag};
        PowerManager m_manager{m_clocks, m_diag, m_telemetry.root(), m_events, m_esc};
    };

    TEST_F(PowerManagerTest, InitFailsWithNoLine)
    {
        esc::EscManager noLine{m_diag, m_backend};
        telemetry::RecordingTelemetry telemetry{m_diag};
        act::ao::ManualActiveObject<PowerEvent> events{PowerManager::QUEUE_CAPACITY};
        PowerManager manager{m_clocks, m_diag, telemetry.root(), events, noLine};
        events.start(manager);

        EXPECT_FALSE(manager.init());

        EXPECT_EQ(events.pending(), 0U);
        EXPECT_EQ(m_sink.linesWith({"ERROR", "esc", "no telemetry line"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"power"}), 0U);
    }

    TEST_F(PowerManagerTest, AsksNothingBeforeTheEscHasBooted)
    {
        start();

        runFor(JUST_BEFORE_BOOT_END);
        EXPECT_TRUE(m_answering.requests.empty());

        runFor(STEP);
        EXPECT_EQ(m_answering.requests, std::vector<std::size_t>{0});
    }

    TEST_F(PowerManagerTest, AHandlerLateByManyPeriodsMakesOneTurn)
    {
        start();
        runFor(BOOT);
        ASSERT_EQ(m_answering.requests.size(), 1U);

        m_system.advance(SECOND);
        EXPECT_EQ(m_events.pending(), 1U);
        m_events.runUntilIdle();

        EXPECT_EQ(m_answering.requests.size(), 2U);
        EXPECT_EQ(m_events.refusedCount(), 0U);
    }

    TEST_F(PowerManagerTest, PublishesTheMeanOfEachRound)
    {
        answerEach();
        start();

        runFor(BOOT + TEN_ROUNDS_AFTER_BOOT);

        const std::vector<telemetry::PublishedSample> published = samples();
        ASSERT_EQ(published.size(), 10U);
        // The fourth output is asked at the last turn of the first round: it has no report yet.
        EXPECT_NEAR(published[0].values.at(0), MEAN_OF_THE_FIRST_ROUND, SCALE);
        expectEachRound(published, 1, MEAN);
    }

    TEST_F(PowerManagerTest, ASampleIsAtTheLogicalTime)
    {
        m_logical.advance(AHEAD);
        start();

        runFor(FIRST_ROUND_END);

        const std::vector<telemetry::PublishedSample> published = samples();
        ASSERT_EQ(published.size(), 1U);
        EXPECT_EQ(published[0].time, m_logical.now());
    }

    TEST_F(PowerManagerTest, ACallOfAnotherStartMakesNoTurn)
    {
        start();
        runFor(BOOT);
        ASSERT_EQ(m_answering.requests.size(), 1U);

        ASSERT_TRUE(m_events.postEvent(PowerTurnDue{ANOTHER_START}));
        m_events.runUntilIdle();

        EXPECT_EQ(m_answering.requests.size(), 1U);
    }

    TEST_F(PowerManagerTest, TheGroupIsTheOneOfTheSpec)
    {
        const telemetry::TelemetryGroup *group = m_telemetry.group(BATTERY);

        ASSERT_NE(group, nullptr);
        EXPECT_EQ(group->naturalHz(), NATURAL_HZ);
        ASSERT_EQ(group->channels().size(), 1U);
        const telemetry::ChannelSpec &channel = group->channels()[0];
        EXPECT_EQ(std::string_view{channel.name}, "voltage");
        EXPECT_EQ(std::string_view{channel.unit}, "V");
        EXPECT_FLOAT_EQ(channel.scale, SCALE);
        EXPECT_FLOAT_EQ(channel.offset, 0.0F);
    }

    TEST_F(PowerManagerTest, NothingIsPublishedWithoutAVoltage)
    {
        answerNone();
        start();

        runFor(SEVEN_SECONDS);

        EXPECT_TRUE(samples().empty());
    }

    TEST_F(PowerManagerTest, AVoltageOfZeroIsNoVoltage)
    {
        answerAll(0.0F);
        start();

        runFor(SEVEN_SECONDS);

        EXPECT_TRUE(samples().empty());
        EXPECT_EQ(m_sink.linesWith({"measuring"}), 0U);
    }

    TEST_F(PowerManagerTest, LogsTheFirstVoltageOnce)
    {
        start();

        runFor(TEN_SECONDS);

        EXPECT_EQ(m_sink.linesWith({"INFO", "measuring: 16.5"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"power"}), 1U);
    }

    TEST_F(PowerManagerTest, SaysOnceThatTheEscDoesNotAnswer)
    {
        answerNone();
        start();

        runFor(JUST_BEFORE_NO_ANSWER);
        EXPECT_EQ(m_sink.linesWith({"power"}), 0U);

        runFor(REST_OF_HALF_A_MINUTE);
        // 50 rounds of 4 turns, the first turn judging no answer.
        EXPECT_EQ(m_sink.linesWith({"INFO",
                                    "no voltage from the ESC yet: is it powered?; dropped: none "
                                    "came 199, wrong size 0, wrong checksum 0, all zero 0"}),
                  1U);
        // Nothing else: the answers dropped before MEASURING are not logged.
        EXPECT_EQ(m_sink.linesWith({"power"}), 1U);
    }

    TEST_F(PowerManagerTest, AnswersOfAWrongSizeFromTheStartAreCounted)
    {
        std::vector<std::uint8_t> bytes = answerAt(VOLTAGE);
        bytes.push_back(0);
        m_answering.answers.fill(bytes);
        start();

        runFor(HALF_A_MINUTE);

        EXPECT_EQ(m_sink.linesWith({"INFO",
                                    "no voltage from the ESC yet: is it powered?; dropped: none "
                                    "came 0, wrong size 199, wrong checksum 0, all zero 0"}),
                  1U);
        EXPECT_EQ(m_sink.linesWith({"power"}), 1U);
    }

    TEST_F(PowerManagerTest, ABatteryPluggedInLateIsMeasured)
    {
        answerNone();
        start();
        runFor(HALF_A_MINUTE);
        ASSERT_TRUE(samples().empty());

        answerAll(VOLTAGE);
        runFor(ROUND * 2);

        EXPECT_EQ(m_sink.linesWith({"INFO", "measuring: 16.5"}), 1U);
        EXPECT_FALSE(samples().empty());
        EXPECT_EQ(m_sink.linesWith({"answer dropped"}), 0U);
    }

    TEST_F(PowerManagerTest, IsLostAfterASecondWithNoVoltage)
    {
        measuring();
        const std::size_t published = samples().size();

        answerNone();
        runFor(JUST_BEFORE_LOSS);
        EXPECT_EQ(m_sink.linesWith({"lost"}), 0U);

        runFor(PAST_LOSS);
        EXPECT_EQ(m_sink.linesWith({"WARN",
                                    "lost: no voltage for 1000 ms",
                                    "last 16.5",
                                    "none came 40, wrong size 0, wrong checksum 0, all zero 0"}),
                  1U);
        // The answer to the last request was on its way.
        EXPECT_LE(samples().size(), published + 1);

        runFor(TEN_SECONDS);
        EXPECT_EQ(m_sink.linesWith({"lost"}), 1U);
        EXPECT_LE(samples().size(), published + 1);
    }

    TEST_F(PowerManagerTest, ComesBack)
    {
        measuring();
        answerNone();
        runFor(TWO_SECONDS);
        ASSERT_EQ(m_sink.linesWith({"lost"}), 1U);
        const std::size_t published = samples().size();

        answerAll(VOLTAGE);
        runFor(ROUND * 2);

        EXPECT_EQ(m_sink.linesWith({"INFO", "measuring: 16.5"}), 2U);
        EXPECT_GT(samples().size(), published);

        // The state entered again: its first answer dropped is logged again.
        ASSERT_EQ(m_sink.linesWith({"answer dropped"}), 1U);
        m_answering.answers[2].clear();
        runFor(ROUND * 2);
        EXPECT_EQ(m_sink.linesWith({"answer dropped"}), 2U);
    }

    TEST_F(PowerManagerTest, OneMotorSilentDoesNotLoseTheVoltage)
    {
        answerEach();
        measuring();
        const std::size_t published = samples().size();
        m_answering.answers[2].clear();

        runFor(TEN_SECONDS);

        ASSERT_EQ(samples().size(), published + SAMPLES_IN_TEN_SECONDS);
        // Its report is gone at the end of the first round after its silence.
        expectEachRound(samples(), published, MEAN_WITHOUT_THE_THIRD);
        EXPECT_EQ(m_sink.linesWith({"lost"}), 0U);
        EXPECT_EQ(m_sink.linesWith({"answer dropped"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"WARN",
                                    "answer dropped: none came, output 3; the next ones are not "
                                    "logged"}),
                  1U);
    }

    TEST_F(PowerManagerTest, ADroppedAnswerThatNeverCameIsLoggedOnce)
    {
        expectDropLogged({}, "none came");
    }

    TEST_F(PowerManagerTest, ADroppedAnswerOfAWrongSizeIsLoggedOnce)
    {
        std::vector<std::uint8_t> bytes = answerAt(VOLTAGE);
        bytes.pop_back();

        expectDropLogged(bytes, "wrong size");
    }

    TEST_F(PowerManagerTest, ADroppedAnswerOfAWrongChecksumIsLoggedOnce)
    {
        std::vector<std::uint8_t> bytes = answerAt(VOLTAGE);
        bytes.back() ^= 1U;

        expectDropLogged(bytes, "wrong checksum");
    }

    TEST_F(PowerManagerTest, ADroppedAnswerAllZeroIsLoggedOnce)
    {
        expectDropLogged(std::vector<std::uint8_t>(esc::ESC_ANSWER_SIZE, 0), "all zero");
    }

} // namespace
} // namespace quadrille::power
