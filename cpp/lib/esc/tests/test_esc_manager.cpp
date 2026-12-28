#include "capture_log_sink.hpp"
#include "fake_esc_backend.hpp"

#include "diag/services/diag_manager.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "esc/services/esc_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <cstddef>
#include <limits>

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
        EXPECT_EQ(m_manager.send({NOT_A_NUMBER, 0.0F, 0.0F, 0.0F}),
                  EscManager::SendResult::SILENT);

        // The two others are logged all the same.
        EXPECT_EQ(m_sink.linesWith({" esc: ", "command not finite"}), 1U);
        EXPECT_EQ(m_sink.linesWith({" esc: ", "send failed"}), 1U);
    }

} // namespace
} // namespace quadrille::esc
