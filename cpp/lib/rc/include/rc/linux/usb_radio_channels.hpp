#pragma once

#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_state.hpp"
#include "rc/linux/usb_switches.hpp"
#include "rc/models/rc_channels.hpp"

namespace quadrille::rc
{

/**
 * @brief The channels of a radio plugged in by USB, each from its input
 * @note A state does not tell a button that the device does not have from one that is not pressed:
 *       isRadio() refuses a device without the inputs that rc uses.
 * @param state Where the inputs of the radio are
 * @param map The input of each channel
 * @param positions The position of the switch of each channel that a button plays, from
 *        UsbSwitches; each at the first by default
 * @return The channels, in microseconds. An axis is brought from its travel, or from its range
 *         when the map gives none, to CHANNEL_MIN_US to CHANNEL_MAX_US, held at the nearest end
 *         when it is out of it; within its dead zone it is at CHANNEL_CENTER_US; past it, it goes
 *         in a straight line from there to its end. A button is at the high end when it is
 *         pressed, else at the low one. A switch is at its position: the first at the low end, the
 *         last at the high one, the same width between two of them. A reversed input goes the other
 *         way. A channel with no input, whose axis the state does not have, whose travel or range
 *         is empty or upside down, or whose switch has less than two positions or not this one, is
 *         at CHANNEL_MIN_US, reversed or not. A button that the device does not have reads as not
 *         pressed: at CHANNEL_MAX_US when the map reverses it
 */
[[nodiscard]] RcChannels channelsOf(const UsbRadioState &state,
                                    const UsbRadioMap &map,
                                    const UsbSwitchPositions &positions = {});

/**
 * @brief Whether a device may be a radio plugged in by USB
 * @param inputs What the device has
 * @param map The input of each channel; empty to take any joystick
 * @return Whether it looks like a joystick, with five axes or more, a button of a joystick or of a
 *         gamepad, and nothing that is touched; has each input that the map gives to the channels
 *         that rc uses, the sticks and the arm switch; and declares, for each of its axes to which
 *         the map gives a travel, the range on which that travel was measured: two joysticks may
 *         have the same axes, not the same ranges
 */
[[nodiscard]] bool isRadio(const UsbDeviceInputs &inputs, const UsbRadioMap &map);

} // namespace quadrille::rc
