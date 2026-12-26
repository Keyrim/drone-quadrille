#include "gazebo/sticks_message.hpp"
#include "sim/models/sticks.hpp"
#include "sim/types/sticks_state.hpp"

#include <gtest/gtest.h>

#include <gz/msgs/header.pb.h>
#include <gz/msgs/joy.pb.h>

namespace quadrille::sim
{
namespace
{

    using std::chrono_literals::operator""ns;

    /** @brief Sticks that are all away from 0, each at a value of its own */
    constexpr Sticks STICKS{.state = SticksState::RECEIVING,
                            .roll = 0.4F,
                            .pitch = 0.32F,
                            .yaw = -0.12F,
                            .throttle = 0.14F};

    TEST(SticksMessageTest, GoesAndComesBack)
    {
        const gz::msgs::Joy message = messageOf(STICKS, 1'500'000'000ns);

        ASSERT_EQ(message.axes_size(), 4);
        EXPECT_FLOAT_EQ(message.axes(0), 0.4F);
        EXPECT_FLOAT_EQ(message.axes(1), 0.32F);
        EXPECT_FLOAT_EQ(message.axes(2), -0.12F);
        EXPECT_FLOAT_EQ(message.axes(3), 0.14F);
        EXPECT_EQ(message.header().stamp().sec(), 1);
        EXPECT_EQ(message.header().stamp().nsec(), 500'000'000);
        EXPECT_EQ(sticksOf(message), STICKS);
    }

    TEST(SticksMessageTest, OnlyReceivingHasAxes)
    {
        for (const SticksState state :
             {SticksState::NO_RADIO, SticksState::LOST, SticksState::PAUSED, SticksState::NO_DRONE})
        {
            Sticks sticks = STICKS;
            sticks.state = state;
            const gz::msgs::Joy message = messageOf(sticks, 0ns);

            EXPECT_EQ(message.axes_size(), 0) << sticksStateName(state);
            EXPECT_EQ(sticksOf(message), (Sticks{.state = state})) << sticksStateName(state);
        }
    }

    TEST(SticksMessageTest, AMessageThatIsNotWholeIsNoDrone)
    {
        // As a joystick of Gazebo sends: axes, and no state.
        gz::msgs::Joy withNoState = messageOf(STICKS, 0ns);
        withNoState.clear_header();
        EXPECT_EQ(sticksOf(withNoState), (Sticks{.state = SticksState::NO_DRONE}));

        gz::msgs::Joy ofAnUnknownState = messageOf(STICKS, 0ns);
        ofAnUnknownState.mutable_header()->mutable_data(0)->set_value(0, "flying");
        EXPECT_EQ(sticksOf(ofAnUnknownState), (Sticks{.state = SticksState::NO_DRONE}));

        gz::msgs::Joy withThreeAxes = messageOf(STICKS, 0ns);
        withThreeAxes.mutable_axes()->RemoveLast();
        EXPECT_EQ(sticksOf(withThreeAxes), (Sticks{.state = SticksState::NO_DRONE}));
    }

} // namespace
} // namespace quadrille::sim
