#include "attitude_rig.hpp"
#include "flight/services/flight_inbox.hpp"
#include "flight/services/flight_manager.hpp"
#include "flight/types/flight_event.hpp"
#include "imu/types/imu_state.hpp"
#include "rc/models/rc_switches.hpp"
#include "rc/types/rc_state.hpp"

#include <gtest/gtest.h>

#include <act_ao/manual_active_object.hpp>

#include <cstddef>
#include <cstdint>
#include <numbers>

namespace quadrille::flight
{
namespace
{

    using imu::ImuState;
    using rc::RcState;

    /** @brief The switches off, the throttle down */
    constexpr rc::RcSwitches OFF{.armed = false, .angle = false, .isThrottleLow = true};

    /** @brief The arm switch on, the throttle down */
    constexpr rc::RcSwitches ON{.armed = true, .angle = false, .isThrottleLow = true};

    /** @brief The inbox over the true attitude and motor, READY and level: the test plays rc and
     *         flight, and counts what is posted to an object that never runs */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class FlightInboxTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            m_rig.start();
            m_rig.tellAttitudeTo(m_inbox);
        }

        /** @return How many events were posted since the last call */
        [[nodiscard]] std::size_t postedSince()
        {
            const std::size_t before = m_counted;
            m_counted = m_events.pending();
            return m_counted - before;
        }

        /** @brief READY and level, what it posted taken */
        void readyAndTaken()
        {
            m_rig.readyAt(0.0F);
            take();
        }

        /** @brief flight takes its wake-up */
        void take()
        {
            m_inbox.clearWakeUp();
            m_counted = m_events.pending();
        }

        /** @brief rc tells a state of the link
         *  @return Whether the inbox says that it posted an event */
        bool linkIs(RcState state)
        {
            return m_inbox.onRcSwitches({.state = state, .time = {}, .switches = {}});
        }

        /** @brief rc tells the switches of a frame
         *  @return Whether the inbox says that it posted an event */
        bool frame(const rc::RcSwitches &switches)
        {
            return m_inbox.onRcSwitches(
                {.state = RcState::RECEIVING, .time = {}, .switches = switches});
        }

        /** @brief The drone turns around X by 30 degrees in 100 samples, in free fall: the
         *         acceleration says nothing of where up is */
        void lean(float way)
        {
            constexpr std::uint32_t LEAN_MS = 100;
            constexpr float RATE = std::numbers::pi_v<float> / 6.0F * 1000.0F / LEAN_MS;
            m_rig.samples(LEAN_MS, {.x = way * RATE, .y = 0.0F, .z = 0.0F}, {});
        }

        /** @brief Beyond the limit of the arming, then back, as many times */
        void crossTheTilt(int times)
        {
            for (int k = 0; k < times; ++k)
            {
                lean(k % 2 == 0 ? 1.0F : -1.0F);
            }
        }

        AttitudeRig m_rig;
        // Never run: the events stay, to be counted.
        act::ao::ManualActiveObject<FlightEvent> m_events{FlightManager::QUEUE_CAPACITY};
        FlightInbox m_inbox{m_rig.motor, m_events};
        std::size_t m_counted{0}; ///< The events posted at the last count
    };

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the counts are
    // the cases themselves, each read where it is used

    TEST_F(FlightInboxTest, PostsTheSwitchesThatChange)
    {
        EXPECT_TRUE(linkIs(RcState::RECEIVING));
        EXPECT_EQ(postedSince(), 1U);
        EXPECT_TRUE(frame(OFF));
        EXPECT_EQ(postedSince(), 1U);
        EXPECT_FALSE(frame(OFF));
        EXPECT_EQ(postedSince(), 0U);

        // Each one changed alone.
        rc::RcSwitches switches = OFF;
        switches.armed = true;
        EXPECT_TRUE(frame(switches));
        EXPECT_EQ(postedSince(), 1U);
        switches.angle = true;
        EXPECT_TRUE(frame(switches));
        EXPECT_EQ(postedSince(), 1U);
        switches.isThrottleLow = false;
        EXPECT_TRUE(frame(switches));
        EXPECT_EQ(postedSince(), 1U);
        EXPECT_FALSE(frame(switches));
        EXPECT_EQ(postedSince(), 0U);
    }

    TEST_F(FlightInboxTest, PostsTheFirstSwitchesOfALink)
    {
        linkIs(RcState::RECEIVING);
        frame(OFF);
        linkIs(RcState::LOST);
        linkIs(RcState::RECEIVING);
        EXPECT_EQ(postedSince(), 4U);

        EXPECT_TRUE(frame(OFF));
        EXPECT_EQ(postedSince(), 1U);
    }

    TEST_F(FlightInboxTest, PostsTheArmSwitchOnlyInFlight)
    {
        linkIs(RcState::RECEIVING);
        frame(OFF);
        frame(ON);
        EXPECT_EQ(postedSince(), 3U);
        m_inbox.setArmed(true);

        for (int k = 0; k < 12; ++k)
        {
            EXPECT_FALSE(frame({.armed = true, .angle = k % 2 == 0, .isThrottleLow = k % 3 == 0}));
        }
        EXPECT_EQ(postedSince(), 0U);

        EXPECT_TRUE(frame({.armed = false, .angle = true, .isThrottleLow = false}));
        EXPECT_EQ(postedSince(), 1U);
    }

    TEST_F(FlightInboxTest, PostsTheModeMovedInFlightOnceDisarmed)
    {
        linkIs(RcState::RECEIVING);
        frame(OFF);
        frame(ON);
        m_inbox.setArmed(true);
        const rc::RcSwitches moved{.armed = true, .angle = true, .isThrottleLow = true};
        EXPECT_FALSE(frame(moved));
        EXPECT_EQ(postedSince(), 3U);

        m_inbox.setArmed(false);

        EXPECT_TRUE(frame(moved));
        EXPECT_EQ(postedSince(), 1U);
        EXPECT_FALSE(frame(moved));
    }

    TEST_F(FlightInboxTest, PostsTheFirstSwitchesOfALinkInFlightToo)
    {
        // The link is back before flight has taken its loss, and said that it disarmed.
        linkIs(RcState::RECEIVING);
        frame(ON);
        m_inbox.setArmed(true);
        linkIs(RcState::LOST);
        linkIs(RcState::RECEIVING);
        EXPECT_EQ(postedSince(), 4U);

        EXPECT_TRUE(frame(ON));
        EXPECT_EQ(postedSince(), 1U);
    }

    TEST_F(FlightInboxTest, PostsNothingWhileNothingChanges)
    {
        m_rig.readyAt(0.0F);
        EXPECT_EQ(postedSince(), 1U);
        // Taken, so that a change would be posted.
        take();

        m_rig.still(1'000);

        EXPECT_EQ(postedSince(), 0U);
    }

    TEST_F(FlightInboxTest, OneWakeUpAtMostWaits)
    {
        readyAndTaken();

        crossTheTilt(10);
        EXPECT_EQ(postedSince(), 1U);

        take();
        crossTheTilt(1);
        EXPECT_EQ(postedSince(), 1U);
    }

    TEST_F(FlightInboxTest, TheTiltIsNotLookedAtInFlight)
    {
        readyAndTaken();
        m_inbox.setArmed(true);
        m_rig.motor.release();

        crossTheTilt(1);
        EXPECT_EQ(postedSince(), 0U);

        // Looked at again once disarmed: it has changed since.
        m_inbox.setArmed(false);
        m_rig.motor.cut();
        m_rig.samples(1, {}, {});
        EXPECT_EQ(postedSince(), 1U);
    }

    TEST_F(FlightInboxTest, PostsACutThatFlightDidNotMake)
    {
        readyAndTaken();
        m_inbox.setArmed(true);
        m_rig.motor.cut();
        m_rig.still(1);
        EXPECT_EQ(postedSince(), 1U);

        take();
        m_inbox.setArmed(false);
        m_rig.motor.release();
        m_rig.still(1);
        EXPECT_EQ(postedSince(), 1U);
    }

    TEST_F(FlightInboxTest, PostsACutThatFollowsAReleaseSeenEarly)
    {
        // The loop sees the release before flight says that it is armed, and wakes it for nothing.
        readyAndTaken();
        m_rig.motor.release();
        m_rig.still(1);
        EXPECT_EQ(postedSince(), 1U);
        m_inbox.setArmed(true);
        take();

        // At the next turn, the motors are not as flight decided again, but for another reason.
        m_rig.motor.cut();
        m_rig.still(1);

        EXPECT_EQ(postedSince(), 1U);
    }

    TEST_F(FlightInboxTest, KeepsALossUntilItIsTaken)
    {
        readyAndTaken();
        // It was STARTING before it was READY.
        EXPECT_TRUE(m_inbox.takeAttitudeLoss());
        EXPECT_FALSE(m_inbox.takeAttitudeLoss());

        m_rig.imuIs(ImuState::LOST);
        m_rig.readyAt(0.0F);

        EXPECT_TRUE(m_inbox.takeAttitudeLoss());
        EXPECT_FALSE(m_inbox.takeAttitudeLoss());
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::flight
