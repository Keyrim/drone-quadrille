#include "rc/utilities/rc_scaling.hpp"

#include "rc/constants/rc_constants.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_commands.hpp"

#include <algorithm>
#include <cstddef>

namespace quadrille::rc::scaling
{

namespace
{

    constexpr float STICK_HALF_RANGE_US{static_cast<float>(CHANNEL_MAX_US - CHANNEL_CENTER_US)};
    constexpr float THROTTLE_RANGE_US{static_cast<float>(CHANNEL_MAX_US - CHANNEL_MIN_US)};

    /** The width of a channel numbered as on the radio */
    float widthOf(const RcChannels &channels, std::size_t channel)
    {
        return static_cast<float>(channels.at(channel - 1));
    }

    /** A stick that rests at the center, from -1 to 1 */
    float stickOf(float widthUs)
    {
        return std::clamp((widthUs - static_cast<float>(CHANNEL_CENTER_US)) / STICK_HALF_RANGE_US,
                          -1.0F,
                          1.0F);
    }

} // namespace

RcCommands commandsOf(const RcChannels &channels)
{
    RcCommands commands;
    commands.roll = stickOf(widthOf(channels, ROLL_CHANNEL));
    commands.pitch = stickOf(widthOf(channels, PITCH_CHANNEL));
    commands.yaw = stickOf(widthOf(channels, YAW_CHANNEL));
    commands.throttle =
        std::clamp((widthOf(channels, THROTTLE_CHANNEL) - static_cast<float>(CHANNEL_MIN_US)) /
                       THROTTLE_RANGE_US,
                   0.0F,
                   1.0F);
    commands.armed = channels.at(ARM_CHANNEL - 1) > ARM_THRESHOLD_US;
    commands.angle = channels.at(MODE_CHANNEL - 1) > MODE_THRESHOLD_US;
    return commands;
}

} // namespace quadrille::rc::scaling
