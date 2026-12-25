#pragma once

#include "rc/models/rc_channels.hpp"

#include <act_os/clock.hpp>

#include <string>

namespace quadrille::rc
{

/** @brief A step of a script played in the place of a radio: each channel goes in a straight line
 *         from its start to its end */
struct RcScriptStep
{
    std::string name;                  ///< For the logs
    act::os::Clock::duration length{}; ///< On the logical clock, above 0
    RcChannels start{};                ///< The channels when it starts
    RcChannels end{};                  ///< Those that it reaches once over; its start to hold them
};

} // namespace quadrille::rc
