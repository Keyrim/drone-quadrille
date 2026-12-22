#include "attitude/constants/loop_timings.hpp"
#include "attitude/models/attitude_data.hpp"
#include "attitude/services/attitude_estimator.hpp"
#include "attitude/services/attitude_manager.hpp"
#include "attitude/types/attitude_event.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/types/heading_state.hpp"
#include "capture_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "imu/models/vector3.hpp"
#include "imu/types/compass_state.hpp"
#include "imu/types/imu_state.hpp"
#include "made_up_imu.hpp"
#include "recording_attitude_listener.hpp"

#include <gtest/gtest.h>

#include <act_ao/manual_active_object.hpp>
#include <act_foundation/pointer_callback.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace quadrille::attitude
{
namespace
{

    using imu::CompassState;
    using imu::ImuState;
    using imu::Vector3;
    using std::chrono::milliseconds;

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class AttitudeManagerTest : public testing::Test
    {
      protected:
        /** @param capacity The most events the object of attitude holds, the one handled included
         */
        explicit AttitudeManagerTest(std::size_t capacity = AttitudeManager::QUEUE_CAPACITY)
            : m_events(capacity),
              m_manager({.system = m_system, .logical = m_logical}, m_diag, m_events, m_listener)
        {
        }

        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_manager.init());
            // Nothing runs before turn(), the start of the object included.
            m_events.start(m_manager);
        }

        /** @brief imu tells a new state */
        void imuIs(ImuState state)
        {
            m_manager.onImuData(m_imu.change(state));
        }

        /** @brief imu tells a sample, a millisecond after the last one */
        void sample(const Vector3 &rate, const Vector3 &acceleration)
        {
            m_manager.onImuData(m_imu.sample(rate, acceleration));
        }

        /** @brief imu tells a turn of the compass */
        void field(const Vector3 &value)
        {
            m_manager.onCompassData(m_imu.compass(CompassState::MEASURING, value));
        }

        /** @brief Run the object of attitude until it has nothing left to handle */
        void turn()
        {
            m_events.runUntilIdle();
        }

        /** @brief Samples of a still drone, a turn each, with no field */
        void still(std::uint32_t samples)
        {
            for (std::uint32_t k = 0; k < samples; ++k)
            {
                sample({}, LEVEL_UP);
                turn();
            }
        }

        /** @brief The IMU measures: the samples of a start, a turn each, a field every
         *         COMPASS_EVERY */
        void measuring()
        {
            imuIs(ImuState::MEASURING);
            turn();
            for (std::uint32_t k = 1; k <= AttitudeEstimator::START_SAMPLES; ++k)
            {
                sample({}, LEVEL_UP);
                if (k % COMPASS_EVERY == 0)
                {
                    field(LEVEL_FIELD);
                }
                turn();
            }
        }

        /** @brief From nothing, the first orientation */
        void ready()
        {
            imuIs(ImuState::STARTING);
            turn();
            ASSERT_EQ(last().state, AttitudeState::STARTING);
            measuring();
            ASSERT_EQ(last().state, AttitudeState::READY);
            ASSERT_EQ(last().heading, HeadingState::CORRECTED);
        }

        [[nodiscard]] const AttitudeData &last() const
        {
            return m_listener.last();
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{{.system = m_system, .logical = m_logical}, m_sink};
        RecordingAttitudeListener m_listener;
        act::ao::ManualActiveObject<AttitudeEvent> m_events;
        AttitudeManager m_manager;
        MadeUpImu m_imu;
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class AttitudeManagerSmallQueueTest : public AttitudeManagerTest
    {
      protected:
        /** @brief The object of attitude holds one event: the one handled, or one waiting */
        AttitudeManagerSmallQueueTest()
            : AttitudeManagerTest(1)
        {
        }
    };

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the counts,
    // the durations and the limits are the cases themselves, each read where it is used

    TEST_F(AttitudeManagerTest, NothingIsCalculatedInTheCallOfImu)
    {
        ready();
        const std::size_t told = m_listener.data.size();

        sample({}, LEVEL_UP);

        EXPECT_EQ(m_listener.data.size(), told);
        EXPECT_EQ(m_events.pending(), 1U);

        turn();

        ASSERT_EQ(m_listener.data.size(), told + 1);
        EXPECT_EQ(last().time, m_imu.time);
    }

    TEST_F(AttitudeManagerTest, ASampleThatComesDuringATurnGetsItsOwn)
    {
        ready();
        const std::size_t told = m_listener.data.size();
        // The thread of imu, of a higher priority, comes in once the turn has taken its deposit.
        m_logical.beforeNextStartOrStop(act::foundation::PointerCallback<>::Of([this] {
            sample({}, LEVEL_UP);
            EXPECT_EQ(m_events.pending(), 2U);
        }));
        sample({}, LEVEL_UP);

        turn();

        EXPECT_EQ(m_listener.data.size(), told + 2);
        EXPECT_EQ(last().time, m_imu.time);
        EXPECT_EQ(m_manager.overwrittenSamples(), 0U);
    }

    TEST_F(AttitudeManagerTest, AFieldAsksForNoTurn)
    {
        ready();

        field(LEVEL_FIELD);

        EXPECT_EQ(m_events.pending(), 0U);
    }

    TEST_F(AttitudeManagerTest, TheListenerIsToldOnceTheFieldIsGiven)
    {
        ready();
        still(AttitudeEstimator::DRIFTING_SAMPLES);
        ASSERT_EQ(last().heading, HeadingState::DRIFTING);
        // The logs show at once that a field is accepted; the attitude told, at the next sample.
        std::size_t corrected = 0;
        m_listener.duringCall = [&] {
            corrected = m_sink.linesWith({"the heading is corrected by the compass"});
        };
        sample({}, LEVEL_UP);
        field(LEVEL_FIELD);

        turn();

        EXPECT_EQ(corrected, 1U);
        EXPECT_EQ(last().time, m_imu.time);
    }

    TEST_F(AttitudeManagerTest, AFieldIsGivenOnce)
    {
        ready();
        sample({}, LEVEL_UP);
        field(LEVEL_FIELD);
        turn();

        // A field given again at each turn would keep the heading corrected.
        still(AttitudeEstimator::DRIFTING_SAMPLES - 1);
        EXPECT_EQ(last().heading, HeadingState::CORRECTED);
        still(1);
        EXPECT_EQ(last().heading, HeadingState::DRIFTING);
    }

    TEST_F(AttitudeManagerTest, ALateTurnCoversTheWholeSpan)
    {
        ready();
        for (int k = 0; k < 5; ++k)
        {
            sample({.x = 1.0F, .y = 0.0F, .z = 0.0F}, LEVEL_UP);
        }
        EXPECT_EQ(m_events.pending(), 1U);
        EXPECT_EQ(m_manager.overwrittenSamples(), 4U);

        turn();

        // 5 ms at 1 rad/s.
        EXPECT_NEAR(m_listener.lastAngles().roll, 0.286F, 0.02F);
    }

    TEST_F(AttitudeManagerTest, AChangeOfStateWrittenOverIsNotASample)
    {
        imuIs(ImuState::MEASURING);
        sample({}, LEVEL_UP);
        turn();

        EXPECT_EQ(m_manager.overwrittenSamples(), 0U);
        ASSERT_EQ(m_listener.data.size(), 1U);
        EXPECT_EQ(last().state, AttitudeState::STARTING);
    }

    TEST_F(AttitudeManagerTest, OnlyASampleWithValuesIsCountedOnceWrittenOver)
    {
        imuIs(ImuState::MEASURING);
        turn();
        m_manager.onImuData(m_imu.emptySample());
        sample({}, LEVEL_UP);
        EXPECT_EQ(m_manager.overwrittenSamples(), 0U);

        // Whatever writes over it.
        imuIs(ImuState::LOST);
        EXPECT_EQ(m_manager.overwrittenSamples(), 1U);
    }

    TEST_F(AttitudeManagerTest, TheLoopBeatsWithoutTheImu)
    {
        // The start of the object only.
        turn();
        m_logical.advance(BACKUP_PERIOD - milliseconds{1});
        EXPECT_EQ(m_events.pending(), 0U);

        m_logical.advance(milliseconds{1});
        turn();
        EXPECT_EQ(m_manager.turnsWithoutSample(), 1U);

        for (int k = 0; k < 2; ++k)
        {
            m_logical.advance(BACKUP_PERIOD);
            turn();
        }
        EXPECT_EQ(m_manager.turnsWithoutSample(), 3U);
        EXPECT_TRUE(m_listener.data.empty());
    }

    TEST_F(AttitudeManagerTest, TheSamplesHoldTheBackupOff)
    {
        imuIs(ImuState::MEASURING);
        turn();
        for (int k = 0; k < 50; ++k)
        {
            m_logical.advance(milliseconds{1});
            // The backup did not post: it would take the sample, and not be counted.
            EXPECT_EQ(m_events.pending(), 0U);
            sample({}, LEVEL_UP);
            turn();
        }
        EXPECT_EQ(m_manager.turnsWithoutSample(), 0U);
    }

    TEST_F(AttitudeManagerTest, ASampleThatComesWithTheBackupIsUsedOnce)
    {
        ready();
        const std::size_t told = m_listener.data.size();
        m_logical.advance(BACKUP_PERIOD);
        sample({}, LEVEL_UP);
        EXPECT_EQ(m_events.pending(), 2U);

        turn();

        EXPECT_EQ(m_listener.data.size(), told + 1);
        EXPECT_EQ(m_manager.turnsWithoutSample(), 0U);

        // That turn started the backup again.
        m_logical.advance(BACKUP_PERIOD - milliseconds{1});
        EXPECT_EQ(m_events.pending(), 0U);
        m_logical.advance(milliseconds{1});
        EXPECT_EQ(m_events.pending(), 1U);
    }

    TEST_F(AttitudeManagerTest, ABackupThatComesAfterTheSampleIsDropped)
    {
        ready();
        const std::size_t told = m_listener.data.size();
        sample({}, LEVEL_UP);
        m_logical.advance(BACKUP_PERIOD);
        EXPECT_EQ(m_events.pending(), 2U);

        turn();

        EXPECT_EQ(m_listener.data.size(), told + 1);
        EXPECT_EQ(m_manager.turnsWithoutSample(), 0U);
    }

    TEST_F(AttitudeManagerTest, TheQueueHoldsTheEventsOfTurnsLongerThanTheBackup)
    {
        ready();
        // The backup is about to fire as the first turn starts, and each turn lasts longer than it:
        // the call of its own start comes before its end.
        m_logical.advance(BACKUP_PERIOD - milliseconds{1});
        std::size_t mostPending = 0;
        m_listener.duringCall = [&] {
            m_logical.advance(BACKUP_PERIOD);
            mostPending = std::max(mostPending, m_events.pending());
        };
        sample({}, LEVEL_UP);
        // Once the wake-up is cleared, before the turn starts the backup again: imu, then the
        // backup.
        m_logical.beforeNextStartOrStop(act::foundation::PointerCallback<>::Of([this] {
            sample({}, LEVEL_UP);
            m_logical.advance(milliseconds{1});
        }));
        ASSERT_TRUE(m_events.runOne());
        // The next wake-up, the call that came before the turn started the backup, and its own.
        EXPECT_EQ(m_events.pending(), 3U);

        // The next turn, with those two calls still behind it, gets a wake-up and a call more.
        m_logical.beforeNextStartOrStop(
            act::foundation::PointerCallback<>::Of([this] { sample({}, LEVEL_UP); }));
        ASSERT_TRUE(m_events.runOne());

        EXPECT_EQ(mostPending, 5U);
        EXPECT_EQ(m_events.refusedCount(), 0U);
    }

    TEST_F(AttitudeManagerTest, TheImuLostThenBack)
    {
        ready();
        imuIs(ImuState::LOST);
        turn();
        EXPECT_EQ(last().state, AttitudeState::LOST);
        const std::size_t told = m_listener.data.size();

        for (int k = 0; k < 3; ++k)
        {
            m_logical.advance(BACKUP_PERIOD);
            turn();
        }
        EXPECT_EQ(m_manager.turnsWithoutSample(), 3U);
        EXPECT_EQ(m_listener.data.size(), told);

        measuring();
        EXPECT_EQ(last().state, AttitudeState::READY);
    }

    TEST_F(AttitudeManagerSmallQueueTest, AWakeUpRefusedIsPostedAtTheNextOne)
    {
        // The backup fills the queue: the wake-up is refused, and counted by the object.
        turn();
        m_logical.advance(BACKUP_PERIOD);
        imuIs(ImuState::STARTING);
        EXPECT_EQ(m_events.refusedCount(), 1U);

        // The turn of the backup takes the deposit.
        turn();
        ASSERT_EQ(m_listener.data.size(), 1U);
        EXPECT_EQ(last().state, AttitudeState::STARTING);
        EXPECT_EQ(m_manager.turnsWithoutSample(), 0U);

        // The flag of the wake-up refused was cleared: the next one is posted.
        imuIs(ImuState::MEASURING);
        EXPECT_EQ(m_events.pending(), 1U);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::attitude
