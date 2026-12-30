#pragma once

#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/types/rc_state.hpp"

#include <act_os/clock.hpp>

#include <optional>

namespace quadrille::rc
{

/** @brief What rc tells in two calls, the sticks and the switches, put together again: a valid
 *         frame, or a change of the state of the link */
struct RcData
{
    RcState state{RcState::STARTING}; ///< The state of the radio link
    /** @brief On the logical clock: the time of the frame, or of the change */
    act::os::Clock::time_point time;
    std::optional<RcCommands> commands; ///< The commands; empty for a change of state
    std::optional<RcChannels> channels; ///< The raw channels; empty with the commands
};

} // namespace quadrille::rc
