#pragma once

#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/types/rc_state.hpp"
#include "time/types/clocks.hpp"

#include <optional>

namespace quadrille::rc
{

/** @brief The data of the radio: a valid frame, or a change of its state */
struct RcData
{
    RcState state{RcState::STARTING};         ///< The state of the radio link
    time::TimePoint<time::LogicalClock> time; ///< The time of the frame, or of the change
    std::optional<RcCommands> commands;       ///< The commands; empty for a change of state
    std::optional<RcChannels> channels;       ///< The raw channels; empty with the commands
};

} // namespace quadrille::rc
