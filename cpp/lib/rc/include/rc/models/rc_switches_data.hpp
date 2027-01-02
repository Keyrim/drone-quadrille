#pragma once

#include "rc/models/rc_switches.hpp"
#include "rc/types/rc_state.hpp"

#include <act_os/clock.hpp>

#include <optional>

namespace quadrille::rc
{

/** @brief The switches of a valid frame, or a change of the state of the link */
struct RcSwitchesData
{
    RcState state{RcState::STARTING}; ///< The state of the radio link
    /** @brief On the logical clock: the time of the frame, or of the change */
    act::os::Clock::time_point time;
    std::optional<RcSwitches> switches; ///< The switches; empty for a change of the state
};

} // namespace quadrille::rc
