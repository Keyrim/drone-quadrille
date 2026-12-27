#pragma once

#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_commands.hpp"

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

} // namespace quadrille::rc::scaling
