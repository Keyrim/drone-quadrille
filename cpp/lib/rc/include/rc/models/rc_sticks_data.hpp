#pragma once

#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_sticks.hpp"

#include <act_os/clock.hpp>

namespace quadrille::rc
{

/** @brief The sticks of a valid frame */
struct RcSticksData
{
    act::os::Clock::time_point time; ///< The time of the frame, on the logical clock
    RcSticks sticks;                 ///< The sticks
    RcChannels channels{};           ///< The raw channels of the frame, those of its switches too
};

} // namespace quadrille::rc
