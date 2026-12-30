#include "attitude/models/rate_setpoint.hpp"
#include "attitude_rig.hpp"
#include "flight/services/pilot_reference.hpp"
#include "flight/types/flight_mode.hpp"
#include "flight/utilities/setpoint_of.hpp"
#include "rc/models/rc_sticks.hpp"
#include "recording_telemetry.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <cstddef>
#include <string_view>
#include <thread>
#include <vector>

namespace quadrille::flight
{
namespace
{

    /** @brief The groups of attitude: the rates that it follows, and what it is asked in angle */
    constexpr std::string_view RATES = "attitude.setpoint";
    constexpr std::string_view WANTED = "attitude.wanted.angles";

    /** @brief How far a value published may be from the one given: a count of its channel */
    constexpr float NEAR = 0.0011F;

    /** @brief Whether the reference is started in angle in a round, else in acro */
    constexpr bool isInAngle(int round)
    {
        return round % 2 == 0;
    }

    /**
     * @brief Wait for a round, with no pause at first: a frame that comes too late never meets the
     *        start
     * @param current The round, which another thread moves
     * @param round The one to wait for
     */
    void waitFor(const std::atomic<int> &current, int round)
    {
        // Longer than a round; past it, the other thread may need this processor.
        constexpr int MOST_SPINS = 200'000;
        for (int spins = 0; current.load() < round; ++spins)
        {
            if (spins > MOST_SPINS)
            {
                std::this_thread::yield();
            }
        }
    }

    /**
     * @brief Count the rounds that attitude ended in the other mode
     * @param turns The rates of the turn that ends each round, the first round first
     * @param angles The angles of those of the turns that were asked some, at the same times
     * @return Their number
     */
    int wrongRounds(const std::vector<telemetry::PublishedSample> &turns,
                    const std::vector<telemetry::PublishedSample> &angles)
    {
        int round = 0;
        int wrong = 0;
        auto next = angles.begin();
        for (const telemetry::PublishedSample &turn : turns)
        {
            ++round;
            const bool hasAngles = next != angles.end() && next->time == turn.time;
            next += hasAngles ? 1 : 0;
            wrong += hasAngles == isInAngle(round) ? 0 : 1;
        }
        return wrong;
    }

    /** @brief The reference over the true attitude, READY and its telemetry on */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class PilotReferenceTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            m_rig.start();
            m_rig.readyAt(0.0F);
            m_rig.telemetry.turnOn();
            ASSERT_TRUE(m_reference.init());
        }

        /** @brief Check that the next turn of attitude follows what some sticks ask in acro */
        void expectRatesOf(const rc::RcSticks &sticks)
        {
            const attitude::RateSetpoint expected = setpointOf(sticks);
            const std::vector<float> rates = m_rig.publishedNext(RATES);
            ASSERT_EQ(rates.size(), 4U);
            EXPECT_NEAR(rates.at(0), expected.rate.x, NEAR);
            EXPECT_NEAR(rates.at(1), expected.rate.y, NEAR);
            EXPECT_NEAR(rates.at(2), expected.rate.z, NEAR);
            EXPECT_NEAR(rates.at(3), expected.throttle, NEAR);
        }

        AttitudeRig m_rig;
        PilotReference m_reference{m_rig.attitude};
    };

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the sticks
    // and the angles are the cases themselves, each read where it is used

    TEST_F(PilotReferenceTest, GivesNothingBeforeItStarts)
    {
        m_reference.take({.roll = 1.0F});

        EXPECT_EQ(m_rig.publishedNext(RATES), (std::vector<float>{0.0F, 0.0F, 0.0F, 0.0F}));
        EXPECT_TRUE(m_rig.publishedNext(WANTED).empty());
    }

    TEST_F(PilotReferenceTest, StartsWithTheLastSticks)
    {
        constexpr rc::RcSticks STICKS{.roll = 0.5F, .throttle = 0.3F};
        m_reference.take(STICKS);

        m_reference.start(FlightMode::ACRO);

        expectRatesOf(STICKS);
        EXPECT_TRUE(m_rig.publishedNext(WANTED).empty());
    }

    TEST_F(PilotReferenceTest, FollowsTheSticksInItsMode)
    {
        m_reference.start(FlightMode::ANGLE);
        m_reference.take({.roll = 0.5F});

        const std::vector<float> wanted = m_rig.publishedNext(WANTED);
        ASSERT_EQ(wanted.size(), 2U);
        EXPECT_NEAR(wanted.at(0), 27.5F, 0.01F);
        EXPECT_NEAR(wanted.at(1), 0.0F, 0.01F);

        m_reference.stop();
        m_reference.start(FlightMode::ACRO);

        EXPECT_TRUE(m_rig.publishedNext(WANTED).empty());
        expectRatesOf({.roll = 0.5F});
        m_reference.take({.pitch = -0.4F, .yaw = 0.2F, .throttle = 0.6F});
        expectRatesOf({.pitch = -0.4F, .yaw = 0.2F, .throttle = 0.6F});
    }

    TEST_F(PilotReferenceTest, GivesNothingOnceStopped)
    {
        m_reference.start(FlightMode::ACRO);
        m_reference.take({.roll = 0.5F});

        m_reference.stop();
        m_reference.take({.roll = -1.0F});

        expectRatesOf({.roll = 0.5F});
    }

    TEST_F(PilotReferenceTest, AStartAgainstAFrameLeavesItsMode)
    {
        // A frame comes from its own thread at the very moment of the start, which moves by a few
        // turns of a loop from a round to the next. Whichever comes last, the setpoint that stays
        // is in the mode of the start: a frame that made its own in the mode before must not give
        // it after.
        constexpr int ROUNDS = 6'000;
        constexpr int LONGEST_WAIT = 60;
        std::atomic<int> released{0};
        std::atomic<int> taken{0};
        std::jthread radio([&] {
            for (int round = 1; round <= ROUNDS; ++round)
            {
                waitFor(released, round);
                m_reference.take({.roll = 0.2F});
                taken.store(round);
            }
        });

        for (int round = 1; round <= ROUNDS; ++round)
        {
            released.store(round);
            for (int turn = 0; turn < round % LONGEST_WAIT; ++turn)
            {
                // Kept by the compiler, as an empty loop would not be.
                std::atomic_signal_fence(std::memory_order_seq_cst);
            }
            m_reference.start(isInAngle(round) ? FlightMode::ANGLE : FlightMode::ACRO);
            waitFor(taken, round);
            // A turn of attitude, which publishes what it is asked.
            m_rig.still(1);
        }
        radio.join();

        const std::vector<telemetry::PublishedSample> turns = m_rig.telemetry.samplesOf(RATES);
        ASSERT_EQ(turns.size(), static_cast<std::size_t>(ROUNDS));
        EXPECT_EQ(wrongRounds(turns, m_rig.telemetry.samplesOf(WANTED)), 0);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::flight
