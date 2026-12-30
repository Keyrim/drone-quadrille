#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/models/rc_sticks.hpp"
#include "rc/models/rc_switches.hpp"
#include "rc/utilities/rc_scaling.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>

namespace quadrille::rc
{

// NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the microseconds
// of the channels as the radio gives them, their indexes, and the commands they scale to

namespace
{

    /** All channels at the center, throttle at its low end */
    RcChannels restingChannels()
    {
        RcChannels channels{};
        channels.fill(1500);
        channels.at(2) = 1000;
        return channels;
    }

} // namespace

TEST(RcScaling, TheCenterIsZero)
{
    const RcCommands commands = scaling::commandsOf(restingChannels());
    EXPECT_FLOAT_EQ(commands.roll, 0.0F);
    EXPECT_FLOAT_EQ(commands.pitch, 0.0F);
    EXPECT_FLOAT_EQ(commands.yaw, 0.0F);
    EXPECT_FLOAT_EQ(commands.throttle, 0.0F);
}

TEST(RcScaling, TheEndsAreOne)
{
    RcChannels channels = restingChannels();
    channels.at(0) = 2000;
    channels.at(1) = 1000;
    channels.at(3) = 2000;
    channels.at(2) = 2000;
    const RcCommands commands = scaling::commandsOf(channels);
    EXPECT_FLOAT_EQ(commands.roll, 1.0F);
    EXPECT_FLOAT_EQ(commands.pitch, -1.0F);
    EXPECT_FLOAT_EQ(commands.yaw, 1.0F);
    EXPECT_FLOAT_EQ(commands.throttle, 1.0F);
}

TEST(RcScaling, ValuesBeyondTheEndsAreHeld)
{
    RcChannels low = restingChannels();
    low.at(0) = 900;
    low.at(1) = 900;
    low.at(3) = 900;
    low.at(2) = 900;
    const RcCommands commandsLow = scaling::commandsOf(low);
    EXPECT_FLOAT_EQ(commandsLow.roll, -1.0F);
    EXPECT_FLOAT_EQ(commandsLow.pitch, -1.0F);
    EXPECT_FLOAT_EQ(commandsLow.yaw, -1.0F);
    EXPECT_FLOAT_EQ(commandsLow.throttle, 0.0F);

    RcChannels high = restingChannels();
    high.at(0) = 2100;
    high.at(1) = 2100;
    high.at(3) = 2100;
    high.at(2) = 2100;
    const RcCommands commandsHigh = scaling::commandsOf(high);
    EXPECT_FLOAT_EQ(commandsHigh.roll, 1.0F);
    EXPECT_FLOAT_EQ(commandsHigh.pitch, 1.0F);
    EXPECT_FLOAT_EQ(commandsHigh.yaw, 1.0F);
    EXPECT_FLOAT_EQ(commandsHigh.throttle, 1.0F);
}

TEST(RcScaling, TheArmThresholdIsStrict)
{
    RcChannels channels = restingChannels();
    channels.at(4) = 1750;
    EXPECT_FALSE(scaling::commandsOf(channels).armed);
    channels.at(4) = 1751;
    EXPECT_TRUE(scaling::commandsOf(channels).armed);
}

TEST(RcScaling, TheModeThresholdIsStrict)
{
    RcChannels channels = restingChannels();
    channels.at(5) = 1000;
    EXPECT_FALSE(scaling::commandsOf(channels).angle);
    channels.at(5) = 1750;
    EXPECT_FALSE(scaling::commandsOf(channels).angle);
    channels.at(5) = 1751;
    EXPECT_TRUE(scaling::commandsOf(channels).angle);
    channels.at(5) = 2000;
    EXPECT_TRUE(scaling::commandsOf(channels).angle);
}

TEST(RcScaling, ASwitchInTheMiddleIsNotOn)
{
    // A radio does not give its middle at 1500 exactly: the FS-i6S gives 1502 over USB.
    for (const std::uint16_t middle : {1498, 1500, 1502, 1550})
    {
        RcChannels channels = restingChannels();
        channels.at(4) = middle;
        channels.at(5) = middle;
        EXPECT_FALSE(scaling::commandsOf(channels).armed) << middle;
        EXPECT_FALSE(scaling::commandsOf(channels).angle) << middle;
    }
}

TEST(RcScaling, EachSwitchHasItsChannel)
{
    RcChannels channels = restingChannels();
    channels.at(4) = 2000; // arm, channel 5
    EXPECT_TRUE(scaling::commandsOf(channels).armed);
    EXPECT_FALSE(scaling::commandsOf(channels).angle);
    channels.at(4) = 1000;
    channels.at(5) = 2000; // mode, channel 6
    EXPECT_FALSE(scaling::commandsOf(channels).armed);
    EXPECT_TRUE(scaling::commandsOf(channels).angle);
}

TEST(RcScaling, EachCommandTakesItsChannel)
{
    RcChannels channels = restingChannels();
    channels.at(0) = 1600; // roll, channel 1
    channels.at(1) = 1700; // pitch, channel 2
    channels.at(2) = 1250; // throttle, channel 3
    channels.at(3) = 1800; // yaw, channel 4
    channels.at(4) = 1900; // arm, channel 5
    const RcCommands commands = scaling::commandsOf(channels);
    EXPECT_FLOAT_EQ(commands.roll, 0.2F);
    EXPECT_FLOAT_EQ(commands.pitch, 0.4F);
    EXPECT_FLOAT_EQ(commands.throttle, 0.25F);
    EXPECT_FLOAT_EQ(commands.yaw, 0.6F);
    EXPECT_TRUE(commands.armed);
}

TEST(RcScaling, TheSticksOfTheCommands)
{
    const RcSticks sticks =
        scaling::sticksOf({.roll = 0.1F, .pitch = -0.2F, .yaw = 0.3F, .throttle = 0.4F});
    EXPECT_FLOAT_EQ(sticks.roll, 0.1F);
    EXPECT_FLOAT_EQ(sticks.pitch, -0.2F);
    EXPECT_FLOAT_EQ(sticks.yaw, 0.3F);
    EXPECT_FLOAT_EQ(sticks.throttle, 0.4F);
}

TEST(RcScaling, TheThrottleIsLowUnderItsLimit)
{
    EXPECT_TRUE(scaling::switchesOf({.throttle = 0.0F}).isThrottleLow);
    EXPECT_TRUE(scaling::switchesOf({.throttle = 0.049F}).isThrottleLow);
    EXPECT_FALSE(scaling::switchesOf({.throttle = 0.05F}).isThrottleLow);
    EXPECT_FALSE(scaling::switchesOf({.throttle = 1.0F}).isThrottleLow);
    EXPECT_FALSE(
        scaling::switchesOf({.throttle = std::numeric_limits<float>::quiet_NaN()}).isThrottleLow);

    // The two switches stay as they are.
    const RcSwitches switches = scaling::switchesOf({.armed = true, .angle = true});
    EXPECT_TRUE(switches.armed);
    EXPECT_TRUE(switches.angle);
    EXPECT_FALSE(scaling::switchesOf({.armed = true}).angle);
    EXPECT_FALSE(scaling::switchesOf({.angle = true}).armed);
}

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace quadrille::rc
