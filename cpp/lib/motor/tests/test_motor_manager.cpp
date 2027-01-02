#include "capture_log_sink.hpp"
#include "fake_esc_backend.hpp"

#include "diag/services/abs_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "esc/services/esc_manager.hpp"
#include "motor/models/motor_config.hpp"
#include "motor/models/motor_spin.hpp"
#include "motor/models/motor_thrusts.hpp"
#include "motor/services/motor_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <atomic>
#include <cstddef>
#include <limits>
#include <stop_token>
#include <string_view>
#include <thread>
#include <vector>

namespace quadrille::motor
{

// NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the thrusts, the
// curves and their commands

namespace
{

    constexpr float NOT_A_NUMBER = std::numeric_limits<float>::quiet_NaN();
    constexpr float INFINITE = std::numeric_limits<float>::infinity();

    /** @brief The four motors stopped */
    constexpr esc::EscCommands STOPS{0.0F, 0.0F, 0.0F, 0.0F};

    /** @brief The four motors at full speed */
    constexpr esc::EscCommands FULL_COMMANDS{1.0F, 1.0F, 1.0F, 1.0F};

    /** @brief The most that the four motors can be asked */
    constexpr MotorThrusts FULL{
        .frontRight = 1.0F, .rearLeft = 1.0F, .frontLeft = 1.0F, .rearRight = 1.0F};

    /** @brief A sink that notes, at each line, how many commands the backend has been given */
    class SentAtEachLineSink : public diag::AbsLogSink
    {
      public:
        explicit SentAtEachLineSink(const esc::FakeEscBackend &backend)
            : m_backend(backend)
        {
        }

        [[nodiscard]] StartResult start() override
        {
            return StartResult::OK;
        }

        void write(std::string_view /*line*/) override
        {
            sentAtLine.push_back(m_backend.sent.size());
        }

        std::vector<std::size_t> sentAtLine; ///< One count per line written, in order

      private:
        const esc::FakeEscBackend &m_backend;
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class MotorManagerTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_esc.init());
        }

        /** @brief The lines of motor, at every level */
        [[nodiscard]] std::size_t lines() const
        {
            return m_sink.linesWith({" motor: "});
        }

        /** @brief Apply the thrusts, and give what the ESC was sent for them */
        [[nodiscard]] esc::EscCommands sentFor(MotorManager &manager, const MotorThrusts &thrusts)
        {
            m_backend.sent.clear();
            EXPECT_EQ(manager.apply(thrusts), esc::EscManager::SendResult::OK);
            EXPECT_EQ(m_backend.sent.size(), 1U);
            return m_backend.sent.empty() ? esc::EscCommands{} : m_backend.sent.back();
        }

        /** @brief Expect four stops for thrusts with a faulty one among them */
        void expectStopsFor(MotorManager &manager, float faulty)
        {
            m_backend.sent.clear();
            EXPECT_EQ(
                manager.apply(
                    {.frontRight = 0.5F, .rearLeft = faulty, .frontLeft = 0.5F, .rearRight = 0.5F}),
                esc::EscManager::SendResult::NOT_FINITE);
            ASSERT_EQ(m_backend.sent.size(), 1U);
            EXPECT_EQ(m_backend.sent.back(), STOPS);
        }

        /** @brief Expect init() to refuse an order, with one line, and nothing to turn by it */
        void expectRefused(const MotorOrder &order)
        {
            m_sink.lines.clear();
            MotorManager manager{m_diag, m_esc, {.order = order}};
            manager.release(); // Too early, as before an init() that succeeds

            EXPECT_FALSE(manager.init());
            EXPECT_EQ(m_sink.linesWith({"ERROR", " motor: ", "not started"}), 1U);
            EXPECT_EQ(lines(), 1U);

            EXPECT_TRUE(manager.isCut());
            manager.release();
            EXPECT_EQ(sentFor(manager, FULL), STOPS);
            EXPECT_EQ(lines(), 1U);
        }

        /**
         * @brief Release the motors, apply full thrusts from a thread without a pause, and cut
         *        them from this one
         * @return How many calls of apply() that started once cut() had returned sent no stops
         */
        [[nodiscard]] int turningAfterACut()
        {
            // The calls of apply() checked once cut() has returned
            constexpr int CHECKED{3};
            std::atomic<bool> hasCut{false}; // cut() has returned
            std::atomic<int> applies{0};
            std::atomic<int> checked{0};
            int turning{0}; // Of the thread, read once it is joined
            m_manager.release();

            std::jthread loop([&](const std::stop_token &stop) {
                while (!stop.stop_requested())
                {
                    const bool startsAfterTheCut = hasCut.load();
                    m_backend.sent.clear();
                    static_cast<void>(m_manager.apply(FULL));
                    if (startsAfterTheCut)
                    {
                        const bool isStopped =
                            !m_backend.sent.empty() && m_backend.sent.back() == STOPS;
                        turning += isStopped ? 0 : 1;
                        ++checked;
                    }
                    ++applies;
                }
            });
            while (applies.load() == 0)
            {
                std::this_thread::yield();
            }
            m_manager.cut();
            hasCut.store(true);
            while (checked.load() < CHECKED)
            {
                std::this_thread::yield();
            }
            loop.request_stop();
            loop.join();
            return turning;
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        time::Clocks m_clocks{.system = m_system, .logical = m_logical};
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{m_clocks, m_sink};
        esc::FakeEscBackend m_backend;
        esc::EscManager m_esc{m_diag, m_backend};
        MotorManager m_manager{m_diag, m_esc, MotorConfig{}};
    };

    TEST_F(MotorManagerTest, StartsCut)
    {
        ASSERT_TRUE(m_manager.init());

        EXPECT_TRUE(m_manager.isCut());
        EXPECT_EQ(sentFor(m_manager, FULL), STOPS);
        // While it is cut, the thrusts are not looked at
        EXPECT_EQ(sentFor(m_manager, {.frontRight = NOT_A_NUMBER, .rearLeft = INFINITE}), STOPS);
        EXPECT_EQ(lines(), 0U);
    }

    TEST_F(MotorManagerTest, StartingKeepsTheMotorsCut)
    {
        // A release made too early is not kept for later
        m_manager.release();
        ASSERT_TRUE(m_manager.init());

        EXPECT_TRUE(m_manager.isCut());
        EXPECT_EQ(sentFor(m_manager, FULL), STOPS);

        m_manager.release();
        EXPECT_EQ(sentFor(m_manager, FULL), FULL_COMMANDS);
    }

    TEST_F(MotorManagerTest, SendsStopsBeforeItsInit)
    {
        m_manager.release();

        EXPECT_EQ(sentFor(m_manager, FULL), STOPS);
        EXPECT_EQ(lines(), 0U);
    }

    TEST_F(MotorManagerTest, TellsTheWayOfItsSettings)
    {
        EXPECT_EQ(MotorManager(m_diag, m_esc, MotorConfig{}).spin(),
                  MotorSpin::FRONT_RIGHT_COUNTERCLOCKWISE);
        EXPECT_EQ(MotorManager(m_diag, m_esc, {.spin = MotorSpin::FRONT_RIGHT_CLOCKWISE}).spin(),
                  MotorSpin::FRONT_RIGHT_CLOCKWISE);
    }

    TEST_F(MotorManagerTest, EachPlaceOnItsOutput)
    {
        MotorManager manager{
            m_diag,
            m_esc,
            {.order = {.frontRight = 3, .rearLeft = 1, .frontLeft = 0, .rearRight = 2},
             .curve = 1.0F}};
        ASSERT_TRUE(manager.init());
        manager.release();
        EXPECT_FALSE(manager.isCut());

        EXPECT_EQ(sentFor(manager, {.frontRight = 1.0F}),
                  (esc::EscCommands{0.0F, 0.0F, 0.0F, 1.0F}));
        EXPECT_EQ(sentFor(manager, {.rearLeft = 1.0F}), (esc::EscCommands{0.0F, 1.0F, 0.0F, 0.0F}));
        EXPECT_EQ(sentFor(manager, {.frontLeft = 1.0F}),
                  (esc::EscCommands{1.0F, 0.0F, 0.0F, 0.0F}));
        EXPECT_EQ(sentFor(manager, {.rearRight = 1.0F}),
                  (esc::EscCommands{0.0F, 0.0F, 1.0F, 0.0F}));
    }

    TEST_F(MotorManagerTest, TheCurveIsApplied)
    {
        ASSERT_TRUE(m_manager.init());
        m_manager.release();

        // The square root, the curve with no value given
        EXPECT_EQ(sentFor(m_manager, {.frontRight = 0.25F}),
                  (esc::EscCommands{0.5F, 0.0F, 0.0F, 0.0F}));
    }

    TEST_F(MotorManagerTest, ACutHolds)
    {
        ASSERT_TRUE(m_manager.init());
        m_manager.release();
        ASSERT_EQ(sentFor(m_manager, FULL), FULL_COMMANDS);

        m_manager.cut();
        EXPECT_TRUE(m_manager.isCut());
        for (int i = 0; i < 10; ++i)
        {
            EXPECT_EQ(sentFor(m_manager, FULL), STOPS);
        }

        m_manager.release();
        EXPECT_EQ(sentFor(m_manager, FULL), FULL_COMMANDS);
    }

    TEST_F(MotorManagerTest, ACutFromAnotherThread)
    {
        constexpr int ROUNDS{1000};
        ASSERT_TRUE(m_manager.init());

        for (int round = 0; round < ROUNDS; ++round)
        {
            ASSERT_EQ(turningAfterACut(), 0) << "round " << round;
        }
    }

    TEST_F(MotorManagerTest, NotANumberStopsAll)
    {
        for (const float curve : {0.0F, 0.55F, 1.0F})
        {
            MotorManager manager{m_diag, m_esc, {.curve = curve}};
            ASSERT_TRUE(manager.init());
            manager.release();

            for (const float faulty : {NOT_A_NUMBER, INFINITE, -INFINITE})
            {
                SCOPED_TRACE(::testing::Message() << faulty << " on the curve " << curve);
                expectStopsFor(manager, faulty);
            }
        }
        // esc logs what is not finite, motor does not log it again: its only lines are the releases
        EXPECT_EQ(m_sink.linesWith({" motor: ", "released"}), 3U);
        EXPECT_EQ(lines(), 3U);
    }

    TEST_F(MotorManagerTest, RefusesABadOrder)
    {
        // An output used twice, then one that does not exist
        expectRefused({.frontRight = 1, .rearLeft = 1, .frontLeft = 2, .rearRight = 3});
        expectRefused({.frontRight = 4, .rearLeft = 1, .frontLeft = 2, .rearRight = 3});
    }

    TEST_F(MotorManagerTest, ReturnsAFailureOfTheEscWithoutLoggingIt)
    {
        ASSERT_TRUE(m_manager.init());
        m_manager.release();
        ASSERT_EQ(sentFor(m_manager, FULL), FULL_COMMANDS); // The release is logged
        ASSERT_EQ(lines(), 1U);

        m_backend.sendResult = esc::AbsEscBackend::SendResult::FAILED;
        EXPECT_EQ(m_manager.apply(FULL), esc::EscManager::SendResult::FAILED);

        EXPECT_EQ(lines(), 1U);
    }

    TEST_F(MotorManagerTest, SendsBeforeItLogsAChangeOfTheCut)
    {
        // Logs of its own, which the sink outlives
        SentAtEachLineSink sink{m_backend};
        diag::DiagManager diag{m_clocks, sink};
        ASSERT_TRUE(diag.init());
        MotorManager manager{diag, m_esc, MotorConfig{}};
        ASSERT_TRUE(manager.init());

        manager.release();
        static_cast<void>(manager.apply(FULL));
        manager.cut();
        static_cast<void>(manager.apply(FULL));

        // The commands of the call that logs are sent already
        EXPECT_EQ(sink.sentAtLine, (std::vector<std::size_t>{1U, 2U}));
    }

    TEST_F(MotorManagerTest, LogsTheCutOnce)
    {
        ASSERT_TRUE(m_manager.init());
        const auto applyThrice = [this] {
            for (int i = 0; i < 3; ++i)
            {
                static_cast<void>(m_manager.apply(FULL));
            }
        };

        // Cut at the start: not a change
        m_manager.cut();
        applyThrice();
        EXPECT_EQ(lines(), 0U);

        m_manager.release();
        EXPECT_EQ(lines(), 0U); // apply() logs, not the call that changes the cut
        applyThrice();
        EXPECT_EQ(m_sink.linesWith({"INFO", " motor: ", "released"}), 1U);
        EXPECT_EQ(lines(), 1U);

        m_manager.cut();
        applyThrice();
        EXPECT_EQ(m_sink.linesWith({"INFO", " motor: ", "cut: the motors are stopped"}), 1U);
        EXPECT_EQ(lines(), 2U);

        m_manager.release();
        applyThrice();
        EXPECT_EQ(m_sink.linesWith({"INFO", " motor: ", "released"}), 2U);
        EXPECT_EQ(lines(), 3U);
    }

    TEST_F(MotorManagerTest, ASilenceCutsUntilARelease)
    {
        ASSERT_TRUE(m_manager.init());
        m_manager.release();
        ASSERT_EQ(sentFor(m_manager, FULL), FULL_COMMANDS);

        ++m_backend.silenceCount;
        EXPECT_EQ(m_manager.apply(FULL), esc::EscManager::SendResult::SILENT);
        EXPECT_EQ(m_backend.sent.back(), STOPS);
        EXPECT_TRUE(m_manager.isCut());
        EXPECT_EQ(m_sink.linesWith({"INFO", " motor: ", "cut: the motors are stopped"}), 1U);
        for (int i = 0; i < 10; ++i)
        {
            EXPECT_EQ(sentFor(m_manager, FULL), STOPS);
        }
        EXPECT_EQ(m_sink.linesWith({"INFO", " motor: ", "cut: the motors are stopped"}), 1U);

        m_manager.release();
        EXPECT_EQ(sentFor(m_manager, FULL), FULL_COMMANDS);
    }

    TEST_F(MotorManagerTest, ASilenceWhileCutIsForgotten)
    {
        ASSERT_TRUE(m_manager.init());
        ASSERT_EQ(sentFor(m_manager, FULL), STOPS);
        ++m_backend.silenceCount;
        EXPECT_EQ(m_manager.apply(FULL), esc::EscManager::SendResult::SILENT);
        EXPECT_EQ(lines(), 0U);

        m_manager.release();
        EXPECT_EQ(sentFor(m_manager, FULL), FULL_COMMANDS);
    }

    TEST_F(MotorManagerTest, AReleaseInASilenceDoesNotTurn)
    {
        ASSERT_TRUE(m_manager.init());
        ASSERT_EQ(sentFor(m_manager, FULL), STOPS);
        ++m_backend.silenceCount;
        m_manager.release();

        EXPECT_EQ(m_manager.apply(FULL), esc::EscManager::SendResult::SILENT);
        EXPECT_EQ(m_backend.sent.back(), STOPS);
        EXPECT_TRUE(m_manager.isCut());
        EXPECT_EQ(sentFor(m_manager, FULL), STOPS);
        EXPECT_EQ(lines(), 0U); // Cut before, cut after: no change
    }

    TEST_F(MotorManagerTest, EachSilenceCuts)
    {
        ASSERT_TRUE(m_manager.init());
        m_manager.release();
        ASSERT_EQ(sentFor(m_manager, FULL), FULL_COMMANDS);

        for (int silence = 0; silence < 2; ++silence)
        {
            SCOPED_TRACE(::testing::Message() << "silence " << silence);
            ++m_backend.silenceCount;
            EXPECT_EQ(m_manager.apply(FULL), esc::EscManager::SendResult::SILENT);
            EXPECT_TRUE(m_manager.isCut());
            EXPECT_EQ(sentFor(m_manager, FULL), STOPS);

            m_manager.release();
            EXPECT_EQ(sentFor(m_manager, FULL), FULL_COMMANDS);
        }
    }

    TEST_F(MotorManagerTest, CountsItsOwnCutsOnly)
    {
        ASSERT_TRUE(m_manager.init());
        m_manager.release();
        ASSERT_EQ(sentFor(m_manager, FULL), FULL_COMMANDS);
        m_manager.cut();
        ASSERT_EQ(sentFor(m_manager, FULL), STOPS);
        EXPECT_EQ(m_manager.ownCuts(), 0U);

        // Cut already: the silence cuts nothing.
        ++m_backend.silenceCount;
        EXPECT_EQ(m_manager.apply(FULL), esc::EscManager::SendResult::SILENT);
        EXPECT_EQ(m_manager.ownCuts(), 0U);

        // Released, then cut by the next turn, before anything was sent: isCut() shows no change.
        ++m_backend.silenceCount;
        m_manager.release();
        EXPECT_EQ(m_manager.apply(FULL), esc::EscManager::SendResult::SILENT);
        EXPECT_TRUE(m_manager.isCut());
        EXPECT_EQ(m_manager.ownCuts(), 1U);
        EXPECT_EQ(sentFor(m_manager, FULL), STOPS);
        EXPECT_EQ(m_manager.ownCuts(), 1U);
    }

    TEST_F(MotorManagerTest, ASilenceCutsWhateverTheThrusts)
    {
        ASSERT_TRUE(m_manager.init());
        m_manager.release();
        ASSERT_EQ(sentFor(m_manager, FULL), FULL_COMMANDS);

        ++m_backend.silenceCount;
        EXPECT_EQ(m_manager.apply({.frontRight = NOT_A_NUMBER}),
                  esc::EscManager::SendResult::SILENT);
        EXPECT_TRUE(m_manager.isCut());

        m_manager.release();
        ASSERT_EQ(sentFor(m_manager, FULL), FULL_COMMANDS);
        ++m_backend.silenceCount;
        m_backend.sendResult = esc::AbsEscBackend::SendResult::FAILED;
        EXPECT_EQ(m_manager.apply(FULL), esc::EscManager::SendResult::SILENT);
        EXPECT_TRUE(m_manager.isCut());
    }

} // namespace

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace quadrille::motor
