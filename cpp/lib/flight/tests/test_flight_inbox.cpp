#include "attitude/types/attitude_state.hpp"
#include "attitude_rig.hpp"
#include "flight/services/flight_inbox.hpp"
#include "flight/services/flight_manager.hpp"
#include "flight/types/flight_event.hpp"
#include "imu/types/imu_state.hpp"
#include "rc/models/rc_switches.hpp"
#include "rc/types/rc_state.hpp"

#include <gtest/gtest.h>

#include <act_ao/abs_active_object_handler.hpp>
#include <act_ao/manual_active_object.hpp>

#include <cstddef>
#include <cstdint>
#include <numbers>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace quadrille::flight
{
namespace
{

    using imu::ImuState;
    using rc::RcState;

    /** @brief The names of events, in the order they were posted */
    using Names = std::vector<std::string>;

    /** @brief The switches off, the throttle down */
    constexpr rc::RcSwitches OFF{.armed = false, .angle = false, .isThrottleLow = true};

    /** @brief Writes an event and what it carries, for a test to read */
    struct NameOf
    {
        std::string operator()(const SwitchesChanged &changed) const
        {
            return std::string{"switches "} + (changed.switches.armed ? "on" : "off") +
                   (changed.switches.angle ? " angle" : " acro") +
                   (changed.switches.isThrottleLow ? " low" : " high");
        }
        std::string operator()(const LinkDown & /*event*/) const
        {
            return "link down";
        }
        std::string operator()(const AttitudeReady & /*event*/) const
        {
            return "attitude ready";
        }
        std::string operator()(const AttitudeNotReady &notReady) const
        {
            return "attitude " + std::string{attitude::attitudeStateName(notReady.state)};
        }
        std::string operator()(const LevelChanged &changed) const
        {
            return changed.isLevel ? "level" : "not level";
        }
        std::string operator()(const MotorsCut & /*event*/) const
        {
            return "motors cut";
        }
        std::string operator()(const PublishDue & /*event*/) const
        {
            return "publish due";
        }
    };

    /** @brief Keeps the name of each event, in order */
    class NamingHandler final : public act::ao::AbsActiveObjectHandler<FlightEvent>
    {
      public:
        void onStart() override
        {
            act::ao::AbsActiveObjectHandler<FlightEvent>::onStart();
        }

        void handle(const FlightEvent &event) override
        {
            names.push_back(std::visit(NameOf{}, event));
        }

        Names names; ///< Those taken since the test read them
    };

    /** @brief The inbox over the true attitude and motor: the test plays rc, imu and the ESC, and
     *         reads what is posted */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class FlightInboxTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            m_rig.start();
            m_rig.tellAttitudeTo(m_inbox);
            m_events.start(m_handler);
        }

        /** @return What was posted since the last call */
        [[nodiscard]] Names posted()
        {
            m_events.runUntilIdle();
            return std::exchange(m_handler.names, {});
        }

        /** @brief Open, READY and level, what it posted read */
        void openAndReady()
        {
            m_inbox.open();
            m_rig.readyAt(0.0F);
            ASSERT_EQ(posted(), (Names{"level", "attitude ready"}));
        }

        /** @brief rc tells a state of the link */
        void linkIs(RcState state)
        {
            m_inbox.onRcSwitches({.state = state, .time = {}, .switches = {}});
        }

        /** @brief rc tells the switches of a frame */
        void frame(const rc::RcSwitches &switches)
        {
            m_inbox.onRcSwitches({.state = RcState::RECEIVING, .time = {}, .switches = switches});
        }

        /** @brief The drone turns around X by some degrees in 20 samples, in free fall: the
         *         acceleration says nothing of where up is */
        void lean(float degrees)
        {
            constexpr std::uint32_t LEAN_MS = 20;
            constexpr float HALF_TURN = 180.0F;
            const float rate = degrees * std::numbers::pi_v<float> / HALF_TURN * 1000.0F / LEAN_MS;
            m_rig.samples(LEAN_MS, {.x = rate, .y = 0.0F, .z = 0.0F}, {});
        }

        /** @brief The next turn of the loop finds that the ESC was sent nothing for too long */
        void silence()
        {
            ++m_rig.backend.silenceCount;
            m_rig.still(1);
        }

        AttitudeRig m_rig;
        NamingHandler m_handler;
        act::ao::ManualActiveObject<FlightEvent> m_events{FlightManager::QUEUE_CAPACITY};
        FlightInbox m_inbox{m_rig.motor, m_events};
    };

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the angles and
    // the counts are the cases themselves, each read where it is used

    TEST_F(FlightInboxTest, PostsNothingUntilItIsOpen)
    {
        // flight may never start: what comes meanwhile would fill a queue that nobody empties.
        m_rig.readyAt(0.0F);
        for (int k = 0; k < 20; ++k)
        {
            lean(k % 2 == 0 ? 40.0F : -40.0F);
            frame({.armed = k % 2 == 0, .angle = false, .isThrottleLow = true});
            linkIs(RcState::LOST);
        }
        EXPECT_EQ(posted(), Names{});

        // What attitude is comes with the next one told.
        m_inbox.open();
        m_rig.still(1);
        EXPECT_EQ(posted(), (Names{"level", "attitude ready"}));
        frame(OFF);
        EXPECT_EQ(posted(), (Names{"switches off acro low"}));
    }

    TEST_F(FlightInboxTest, PostsTheSwitchesThatChange)
    {
        m_inbox.open();
        frame(OFF);
        frame(OFF);
        EXPECT_EQ(posted(), (Names{"switches off acro low"}));

        // Each one changed alone.
        rc::RcSwitches switches = OFF;
        switches.armed = true;
        frame(switches);
        frame(switches);
        EXPECT_EQ(posted(), (Names{"switches on acro low"}));
        switches.angle = true;
        frame(switches);
        EXPECT_EQ(posted(), (Names{"switches on angle low"}));
        switches.isThrottleLow = false;
        frame(switches);
        frame(switches);
        EXPECT_EQ(posted(), (Names{"switches on angle high"}));
    }

    TEST_F(FlightInboxTest, PostsALossThenTheFirstSwitchesOfTheLink)
    {
        m_inbox.open();
        linkIs(RcState::RECEIVING);
        EXPECT_EQ(posted(), Names{});
        frame(OFF);
        linkIs(RcState::LOST);
        linkIs(RcState::RECEIVING);
        frame(OFF);
        EXPECT_EQ(posted(), (Names{"switches off acro low", "link down", "switches off acro low"}));
    }

    TEST_F(FlightInboxTest, PostsEachStateOfTheAttitude)
    {
        openAndReady();

        m_rig.imuIs(ImuState::LOST);
        EXPECT_EQ(posted(), (Names{"attitude lost"}));
        // Level as before: the tilt says nothing new.
        m_rig.readyAt(0.0F);
        EXPECT_EQ(posted(), (Names{"attitude starting", "attitude ready"}));
        // The tilt is told before READY, so that it is never taken with that of before.
        m_rig.readyAt(90.0F);
        EXPECT_EQ(posted(), (Names{"attitude starting", "not level", "attitude ready"}));
    }

    TEST_F(FlightInboxTest, PostsNothingWhileNothingChanges)
    {
        openAndReady();

        m_rig.still(1'000);

        EXPECT_EQ(posted(), Names{});
    }

    TEST_F(FlightInboxTest, ATiltThatShakesPostsOnce)
    {
        openAndReady();
        lean(24.0F);
        EXPECT_EQ(posted(), Names{});

        for (int k = 0; k < 20; ++k)
        {
            lean(k % 2 == 0 ? 2.0F : -2.0F);
        }
        EXPECT_EQ(posted(), (Names{"not level"}));

        // From 24 degrees to 22.
        lean(-2.0F);
        EXPECT_EQ(posted(), (Names{"level"}));
    }

    TEST_F(FlightInboxTest, PostsTheCutsOfMotorOnly)
    {
        openAndReady();
        m_rig.motor.release();
        m_rig.still(1);
        m_rig.motor.cut();
        m_rig.still(1);
        // Cut already: the silence cuts nothing.
        silence();
        EXPECT_EQ(posted(), Names{});

        m_rig.motor.release();
        m_rig.still(1);
        silence();
        m_rig.still(1);
        EXPECT_EQ(posted(), (Names{"motors cut"}));

        // In the very turn of the release.
        m_rig.motor.release();
        silence();
        m_rig.still(1);
        EXPECT_EQ(posted(), (Names{"motors cut"}));
    }

    TEST_F(FlightInboxTest, APublishDueThatIsRefusedIsDropped)
    {
        for (std::size_t k = 0; k < FlightManager::QUEUE_CAPACITY + 3; ++k)
        {
            m_inbox.onPublishDue();
        }

        EXPECT_EQ(posted(), Names(FlightManager::QUEUE_CAPACITY, "publish due"));
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::flight
