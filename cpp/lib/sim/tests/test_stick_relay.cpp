#include "drone_link_player.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/models/rc_data.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "rc/types/rc_state.hpp"
#include "sim/models/step_answer.hpp"
#include "sim/models/sticks.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/services/step_active_object.hpp"
#include "sim/types/sticks_state.hpp"
#include "stick_relay.hpp"

#include <gtest/gtest.h>

#include <act_ao/abs_active_object_handler.hpp>

#include <chrono>
#include <cstddef>
#include <optional>

namespace quadrille
{
namespace
{

    using namespace std::chrono_literals;
    using sim::Sticks;
    using sim::SticksState;

    /** @brief What the queue of these tests holds */
    constexpr std::size_t CAPACITY = 8;

    /** @brief A frame of the radio, the arm switch on */
    const rc::RcData FRAME{
        .state = rc::RcState::RECEIVING,
        .time = {},
        .commands =
            rc::RcCommands{
                .roll = 0.4F, .pitch = 0.32F, .yaw = -0.12F, .throttle = 0.14F, .armed = true},
        .channels = {},
    };

    /** @brief The sticks of FRAME */
    constexpr Sticks STICKS{.state = SticksState::RECEIVING,
                            .roll = 0.4F,
                            .pitch = 0.32F,
                            .yaw = -0.12F,
                            .throttle = 0.14F};

    /** @brief In the place of rc: it tells the relay what the test posts, in a step */
    class Teller final : public act::ao::AbsActiveObjectHandler<rc::RcData>
    {
      public:
        explicit Teller(rc::AbsRcListener &listener)
            : m_listener(listener)
        {
        }

        void handle(const rc::RcData &data) override
        {
            m_listener.onRcData(data);
        }

      private:
        rc::AbsRcListener &m_listener;
    };

    class StickRelayTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_gazebo.join(m_sim, 0ms));
            m_events.start(m_teller);
            m_sim.startSteps({m_events});
        }

        void TearDown() override
        {
            // Before what the steps call is destroyed.
            m_sim.stop();
        }

        /** @brief Have rc tell something in the next step, or before it */
        void tell(const rc::RcData &data)
        {
            ASSERT_TRUE(m_events.postEvent(data));
        }

        /** @brief Make a step, and get the sticks of its answer */
        [[nodiscard]] std::optional<Sticks> step()
        {
            m_time += 1ms;
            const std::optional<sim::StepAnswer> answer = m_gazebo.step(m_time);
            return answer.has_value() ? std::optional{answer->sticks} : std::nullopt;
        }

        sim::DroneLinkPlayer m_gazebo;
        sim::SimManager m_sim{m_gazebo.config()};
        StickRelay m_relay{m_sim};
        Teller m_teller{m_relay};
        sim::StepActiveObject<rc::RcData, CAPACITY> m_events;
        std::chrono::milliseconds m_time{0};
    };

    TEST_F(StickRelayTest, NoFrameIsNoRadio)
    {
        EXPECT_EQ(step(), (Sticks{.state = SticksState::NO_RADIO}));
    }

    TEST_F(StickRelayTest, AFrameGivesItsSticks)
    {
        tell(FRAME);

        EXPECT_EQ(step(), STICKS);
    }

    TEST_F(StickRelayTest, TheSticksStayInEachAnswer)
    {
        tell(FRAME);
        ASSERT_EQ(step(), STICKS);

        EXPECT_EQ(step(), STICKS);
        EXPECT_EQ(step(), STICKS);
    }

    TEST_F(StickRelayTest, TheChangeAloneGivesNoStick)
    {
        tell({.state = rc::RcState::RECEIVING, .time = {}, .commands = {}, .channels = {}});

        EXPECT_EQ(step(), (Sticks{.state = SticksState::NO_RADIO}));
    }

    TEST_F(StickRelayTest, ALossTakesTheSticksAway)
    {
        tell(FRAME);
        ASSERT_EQ(step(), STICKS);

        tell({.state = rc::RcState::LOST, .time = {}, .commands = {}, .channels = {}});

        EXPECT_EQ(step(), (Sticks{.state = SticksState::LOST}));
    }

} // namespace
} // namespace quadrille
