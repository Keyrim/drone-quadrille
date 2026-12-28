#include "answering_esc.hpp"
#include "capture_log_sink.hpp"
#include "fake_esc_backend.hpp"
#include "fake_uart_port.hpp"

#include "diag/services/diag_manager.hpp"
#include "esc/models/esc_answer_counts.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/models/esc_report.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "esc/services/esc_manager.hpp"
#include "esc/services/esc_report_line.hpp"
#include "time/types/clocks.hpp"
#include "uart/services/abs_uart_port.hpp"

#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

namespace quadrille::esc
{
namespace
{

    constexpr float NOT_A_NUMBER = std::numeric_limits<float>::quiet_NaN();
    constexpr float INFINITE = std::numeric_limits<float>::infinity();

    /** @brief The four motors stopped */
    constexpr EscCommands STOPS{0.0F, 0.0F, 0.0F, 0.0F};

    /** @brief Commands with nothing to limit */
    constexpr EscCommands COMMANDS{0.0F, 0.25F, 0.5F, 1.0F};

    /** @brief Commands that turn the four motors, for a faulty value to stop */
    constexpr EscCommands TURNING{0.5F, 0.5F, 0.5F, 0.5F};

    /** @brief What the outputs of the ESC measure, each with its own voltage */
    constexpr std::array<float, ESC_OUTPUTS> VOLTAGES{16.0F, 16.25F, 16.5F, 16.75F};
    constexpr EscReport MEASURED{
        .temperature = 25.0F, .current = 1.5F, .consumption = 120.0F, .electricalSpeed = 42000.0F};

    /** @brief Check a report: what every output measures, and the voltage of its own */
    void expectReport(const std::optional<EscReport> &report, float voltage)
    {
        ASSERT_TRUE(report.has_value());
        const EscReport values = report.value_or(EscReport{});
        EXPECT_FLOAT_EQ(values.temperature, MEASURED.temperature);
        EXPECT_FLOAT_EQ(values.voltage, voltage);
        EXPECT_FLOAT_EQ(values.current, MEASURED.current);
        EXPECT_FLOAT_EQ(values.consumption, MEASURED.consumption);
        EXPECT_FLOAT_EQ(values.electricalSpeed, MEASURED.electricalSpeed);
    }

    /** @brief The length of the runs of failures of the tests */
    constexpr int RUN = 5;

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class EscManagerTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
        }

        /** @brief The lines of esc, at every level */
        [[nodiscard]] std::size_t lines() const
        {
            return m_sink.linesWith({" esc: "});
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        time::Clocks m_clocks{.system = m_system, .logical = m_logical};
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{m_clocks, m_sink};
        FakeEscBackend m_backend;
        EscManager m_manager{m_diag, m_backend};
        std::array<std::uint8_t, EscReportLine::RECEIVE_RING_SIZE> m_ring{};
        uart::FakeUartPort m_port{m_ring};
        AnsweringEsc m_esc{m_port};
        EscReportLine m_line{m_port, m_esc};
        /** The same backend, with a telemetry line */
        EscManager m_reporting{m_diag, m_backend, m_line};
    };

    TEST_F(EscManagerTest, StartsItsBackend)
    {
        EXPECT_TRUE(m_manager.init());
        EXPECT_EQ(m_backend.starts, 1U);
        EXPECT_EQ(lines(), 0U);
    }

    TEST_F(EscManagerTest, FailsWithABusyBackend)
    {
        m_backend.startResult = AbsEscBackend::StartResult::BUSY;
        EXPECT_FALSE(m_manager.init());
        EXPECT_EQ(m_sink.linesWith({"ERROR", " esc: ", "not started: the backend is busy"}), 1U);
        EXPECT_EQ(lines(), 1U);
    }

    TEST_F(EscManagerTest, FailsWithoutAnOutput)
    {
        m_backend.startResult = AbsEscBackend::StartResult::NO_OUTPUT;
        EXPECT_FALSE(m_manager.init());
        EXPECT_EQ(m_sink.linesWith({"ERROR", " esc: ", "not started: no output"}), 1U);
        EXPECT_EQ(lines(), 1U);
    }

    TEST_F(EscManagerTest, SendsWhatItIsGiven)
    {
        ASSERT_TRUE(m_manager.init());
        EXPECT_TRUE(m_backend.sent.empty());

        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::OK);

        ASSERT_EQ(m_backend.sent.size(), 1U);
        EXPECT_EQ(m_backend.sent.back(), COMMANDS);
        EXPECT_EQ(lines(), 0U);
    }

    TEST_F(EscManagerTest, LimitsEachCommand)
    {
        ASSERT_TRUE(m_manager.init());

        EXPECT_EQ(m_manager.send({-0.1F, 1.5F, 0.0F, 1.0F}), EscManager::SendResult::OK);

        ASSERT_EQ(m_backend.sent.size(), 1U);
        EXPECT_EQ(m_backend.sent.back(), (EscCommands{0.0F, 1.0F, 0.0F, 1.0F}));
    }

    TEST_F(EscManagerTest, StopsOnAFaultyValue)
    {
        ASSERT_TRUE(m_manager.init());

        for (const float faulty : {NOT_A_NUMBER, INFINITE, -INFINITE})
        {
            for (std::size_t output = 0; output < ESC_OUTPUTS; ++output)
            {
                SCOPED_TRACE(::testing::Message() << faulty << " on the output " << output);
                EscCommands commands = TURNING;
                commands.at(output) = faulty;
                m_backend.sent.clear();

                EXPECT_EQ(m_manager.send(commands), EscManager::SendResult::NOT_FINITE);

                ASSERT_EQ(m_backend.sent.size(), 1U);
                EXPECT_EQ(m_backend.sent.back(), STOPS);
            }
        }
    }

    TEST_F(EscManagerTest, LogsARunOfFailuresOnce)
    {
        ASSERT_TRUE(m_manager.init());

        m_backend.sendResult = AbsEscBackend::SendResult::FAILED;
        for (int i = 0; i < RUN; ++i)
        {
            EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::FAILED);
        }
        EXPECT_EQ(m_sink.linesWith({"ERROR", " esc: ", "send failed"}), 1U);
        EXPECT_EQ(lines(), 1U);

        m_backend.sendResult = AbsEscBackend::SendResult::OK;
        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::OK);
        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::OK);
        EXPECT_EQ(m_sink.linesWith({" esc: ", "no frame lost any more, failed sends: 5"}), 1U);
        EXPECT_EQ(lines(), 2U);

        for (int i = 0; i < RUN; ++i)
        {
            EXPECT_EQ(m_manager.send({NOT_A_NUMBER, 0.0F, 0.0F, 0.0F}),
                      EscManager::SendResult::NOT_FINITE);
        }
        EXPECT_EQ(m_sink.linesWith({"ERROR", " esc: ", "not finite"}), 1U);
        EXPECT_EQ(lines(), 3U);

        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::OK);
        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::OK);
        EXPECT_EQ(m_sink.linesWith({" esc: ", "finite again, faulty ones: 5"}), 1U);
        EXPECT_EQ(lines(), 4U);
    }

    TEST_F(EscManagerTest, CountsAFaultyValueAndAFailureApart)
    {
        ASSERT_TRUE(m_manager.init());
        m_backend.sendResult = AbsEscBackend::SendResult::FAILED;

        // Both at once: the faulty value is the one returned.
        EXPECT_EQ(m_manager.send({NOT_A_NUMBER, 0.0F, 0.0F, 0.0F}),
                  EscManager::SendResult::NOT_FINITE);
        // The run of faulty values ends, the run of failures goes on.
        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::FAILED);
        m_backend.sendResult = AbsEscBackend::SendResult::OK;
        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::OK);

        EXPECT_EQ(m_sink.linesWith({" esc: ", "finite again, faulty ones: 1"}), 1U);
        EXPECT_EQ(m_sink.linesWith({" esc: ", "no frame lost any more, failed sends: 2"}), 1U);
        EXPECT_EQ(lines(), 4U);
    }

    TEST_F(EscManagerTest, LogsASilence)
    {
        ASSERT_TRUE(m_manager.init());
        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::OK);

        m_backend.silenceCount = 1;
        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::SILENT);
        EXPECT_EQ(m_sink.linesWith({"WARN", " esc: ", "no command for 30 ms"}), 1U);

        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::OK);
        EXPECT_EQ(lines(), 1U);

        m_backend.silenceCount = 3;
        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::SILENT);
        EXPECT_EQ(m_sink.linesWith({"WARN", " esc: ", "no command for 30 ms"}), 2U);
        EXPECT_EQ(lines(), 2U);
    }

    TEST_F(EscManagerTest, TakesTheSilencesBeforeItsFirstSendAsTheyAre)
    {
        ASSERT_TRUE(m_manager.init());
        m_backend.silenceCount = 2;

        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::OK);

        EXPECT_EQ(lines(), 0U);
    }

    TEST_F(EscManagerTest, SendsStopsOnceAfterASilence)
    {
        ASSERT_TRUE(m_manager.init());
        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::OK);

        m_backend.silenceCount = 1;
        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::SILENT);
        EXPECT_EQ(m_backend.sent.back(), STOPS);

        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::OK);
        EXPECT_EQ(m_backend.sent.back(), COMMANDS);
    }

    TEST_F(EscManagerTest, ASilenceComesBeforeTheOtherResults)
    {
        ASSERT_TRUE(m_manager.init());
        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::OK);

        m_backend.silenceCount = 1;
        m_backend.sendResult = AbsEscBackend::SendResult::FAILED;
        EXPECT_EQ(m_manager.send({NOT_A_NUMBER, 0.0F, 0.0F, 0.0F}), EscManager::SendResult::SILENT);

        // The two others are logged all the same.
        EXPECT_EQ(m_sink.linesWith({" esc: ", "command not finite"}), 1U);
        EXPECT_EQ(m_sink.linesWith({" esc: ", "send failed"}), 1U);
    }

    TEST_F(EscManagerTest, HasNoReportWithoutALine)
    {
        ASSERT_TRUE(m_manager.init());

        EXPECT_EQ(m_manager.startReports(), EscManager::StartReportsResult::NO_LINE);
        EXPECT_EQ(m_sink.linesWith({"ERROR", " esc: ", "reports not started: no telemetry line"}),
                  1U);
        EXPECT_EQ(lines(), 1U);

        m_manager.turnReports();
        const EscReports reports = m_manager.reports();
        const EscCounts counts = m_manager.answerCounts();
        for (std::size_t output = 0; output < ESC_OUTPUTS; ++output)
        {
            EXPECT_FALSE(reports.at(output).has_value()) << "output " << output;
            EXPECT_EQ(counts.at(output).requests, 0U) << "output " << output;
        }

        EXPECT_EQ(m_manager.send(COMMANDS), EscManager::SendResult::OK);
        ASSERT_EQ(m_backend.sent.size(), 1U);
        EXPECT_EQ(m_backend.sent.back(), COMMANDS);
    }

    TEST_F(EscManagerTest, TheMotorsRunWithALineThatIsBusy)
    {
        m_port.startResult = uart::AbsUartPort::StartResult::BUSY;
        ASSERT_TRUE(m_reporting.init());

        EXPECT_EQ(m_reporting.startReports(), EscManager::StartReportsResult::NO_LINE);
        EXPECT_EQ(m_sink.linesWith(
                      {"ERROR", " esc: ", "reports not started: the telemetry line is busy"}),
                  1U);
        EXPECT_EQ(lines(), 1U);

        m_reporting.turnReports();
        EXPECT_TRUE(m_esc.requests.empty());
        EXPECT_EQ(m_reporting.send(COMMANDS), EscManager::SendResult::OK);
        ASSERT_EQ(m_backend.sent.size(), 1U);
        EXPECT_EQ(m_backend.sent.back(), COMMANDS);
    }

    TEST_F(EscManagerTest, GivesTheReportsOfItsLine)
    {
        for (std::size_t output = 0; output < ESC_OUTPUTS; ++output)
        {
            EscReport measured = MEASURED;
            measured.voltage = VOLTAGES.at(output);
            m_esc.answers.at(output) = answerOf(measured);
        }
        ASSERT_TRUE(m_reporting.init());
        ASSERT_EQ(m_reporting.startReports(), EscManager::StartReportsResult::OK);

        // One turn to ask each output, and one more to judge the answer of the last.
        for (std::size_t turn = 0; turn <= ESC_OUTPUTS; ++turn)
        {
            m_reporting.turnReports();
        }

        const EscReports reports = m_reporting.reports();
        for (std::size_t output = 0; output < ESC_OUTPUTS; ++output)
        {
            SCOPED_TRACE(::testing::Message() << "output " << output);
            expectReport(reports.at(output), VOLTAGES.at(output));
        }
        EXPECT_EQ(m_reporting.answerCounts().at(0).valid, 1U);
        EXPECT_EQ(lines(), 0U);
    }

    TEST_F(EscManagerTest, InitStartsNoLine)
    {
        ASSERT_TRUE(m_reporting.init());

        m_reporting.turnReports();

        EXPECT_TRUE(m_esc.requests.empty());
    }

} // namespace
} // namespace quadrille::esc
