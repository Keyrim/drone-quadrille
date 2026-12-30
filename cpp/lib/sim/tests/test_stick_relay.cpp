#include "drone_link_player.hpp"
#include "rc/models/rc_sticks_data.hpp"
#include "rc/models/rc_switches.hpp"
#include "rc/models/rc_switches_data.hpp"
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
#include <variant>

namespace quadrille
{
namespace
{

    using namespace std::chrono_literals;
    using sim::Sticks;
    using sim::SticksState;

    /** @brief What the queue of these tests holds */
    constexpr std::size_t CAPACITY = 8;

    /** @brief What rc tells by one call: the sticks, or the switches */
    using Told = std::variant<rc::RcSticksData, rc::RcSwitchesData>;

    /** @brief The two halves of a frame of the radio, the arm switch on */
    constexpr rc::RcSticksData FRAME_STICKS{
        .time = {},
        .sticks = {.roll = 0.4F, .pitch = 0.32F, .yaw = -0.12F, .throttle = 0.14F},
        .channels = {},
    };
    constexpr rc::RcSwitchesData FRAME_SWITCHES{
        .state = rc::RcState::RECEIVING,
        .time = {},
        .switches = rc::RcSwitches{.armed = true},
    };

    /** @brief The sticks of the frame */
    constexpr Sticks STICKS{.state = SticksState::RECEIVING,
                            .roll = 0.4F,
                            .pitch = 0.32F,
                            .yaw = -0.12F,
                            .throttle = 0.14F};

    /** @brief In the place of rc: it tells the relay what the test posts, in a step */
    class Teller final : public act::ao::AbsActiveObjectHandler<Told>
    {
      public:
        explicit Teller(rc::AbsRcListener &listener)
            : m_listener(listener)
        {
        }

        void handle(const Told &told) override
        {
            if (const auto *const sticks = std::get_if<rc::RcSticksData>(&told); sticks != nullptr)
            {
                m_listener.onRcSticks(*sticks);
            }
            else if (const auto *const switches = std::get_if<rc::RcSwitchesData>(&told);
                     switches != nullptr)
            {
                m_listener.onRcSwitches(*switches);
            }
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
        void tell(const Told &told)
        {
            ASSERT_TRUE(m_events.postEvent(told));
        }

        /** @brief Have rc tell a frame, in its order, in the next step or before it */
        void tellFrame()
        {
            tell(FRAME_STICKS);
            tell(FRAME_SWITCHES);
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
        sim::StepActiveObject<Told, CAPACITY> m_events;
        std::chrono::milliseconds m_time{0};
    };

    TEST_F(StickRelayTest, NoFrameIsNoRadio)
    {
        EXPECT_EQ(step(), (Sticks{.state = SticksState::NO_RADIO}));
    }

    TEST_F(StickRelayTest, AFrameGivesItsSticks)
    {
        tellFrame();

        EXPECT_EQ(step(), STICKS);
    }

    TEST_F(StickRelayTest, TheSticksStayInEachAnswer)
    {
        tellFrame();
        ASSERT_EQ(step(), STICKS);

        EXPECT_EQ(step(), STICKS);
        EXPECT_EQ(step(), STICKS);
    }

    TEST_F(StickRelayTest, TheChangeAloneGivesNoStick)
    {
        tell(rc::RcSwitchesData{.state = rc::RcState::RECEIVING, .time = {}, .switches = {}});

        EXPECT_EQ(step(), (Sticks{.state = SticksState::NO_RADIO}));
    }

    TEST_F(StickRelayTest, ALossTakesTheSticksAway)
    {
        tellFrame();
        ASSERT_EQ(step(), STICKS);

        tell(rc::RcSwitchesData{.state = rc::RcState::LOST, .time = {}, .switches = {}});

        EXPECT_EQ(step(), (Sticks{.state = SticksState::LOST}));
    }

} // namespace
} // namespace quadrille
