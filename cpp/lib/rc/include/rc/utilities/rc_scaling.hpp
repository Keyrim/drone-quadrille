#pragma once

#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/models/rc_sticks.hpp"
#include "rc/models/rc_switches.hpp"

namespace quadrille::rc::scaling
{

/**
 * @brief The commands of the pilot from the channels of a frame
 * @param channels The channels, in microseconds
 * @return Roll, pitch and yaw from -1 to 1 around the center, throttle from 0 to 1, armed above
 *         the arm threshold, angle above that of the mode; each stick held within its range, as a
 *         radio may go past its ends
 */
[[nodiscard]] RcCommands commandsOf(const RcChannels &channels);

/**
 * @brief The sticks among the commands of the pilot
 * @param commands The commands
 * @return The four sticks, as they are
 */
[[nodiscard]] RcSticks sticksOf(const RcCommands &commands);

/**
 * @brief What the pilot asks for by yes or no among the commands
 * @param commands The commands
 * @return The two switches, as they are, and whether the throttle is under THROTTLE_LOW_LIMIT; one
 *         that is not a number is not low
 */
[[nodiscard]] RcSwitches switchesOf(const RcCommands &commands);

} // namespace quadrille::rc::scaling
