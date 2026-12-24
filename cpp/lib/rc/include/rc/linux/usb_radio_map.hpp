#pragma once

#include "rc/models/rc_channels.hpp"

#include <linux/input-event-codes.h>

#include <array>
#include <cstdint>
#include <optional>

namespace quadrille::rc
{

/** @brief An input of a radio plugged in by USB, as Linux numbers those of a joystick */
struct UsbRadioInput
{
    /** @brief What an input is */
    enum class Kind : std::uint8_t
    {
        AXIS,  ///< An axis, which goes from one end of its range to the other
        BUTTON ///< A button, pressed or not
    };

    Kind kind{Kind::AXIS};  ///< What it is
    std::uint16_t code{0};  ///< Its code in linux/input-event-codes.h: an ABS_, or a BTN_
    bool isReversed{false}; ///< Whether it goes the other way than its channel
};

/** @brief The input of each channel, channel 1 first (index 0); empty for a channel with none */
using UsbRadioMap = std::array<std::optional<UsbRadioInput>, CHANNEL_COUNT>;

/**
 * @brief The inputs of the FlySky FS-i6S; the channels 7 to 14 have none
 * @note Expected, not measured: the axes in the order of the channels, the arm switch on the fifth.
 *       TBD: which input each stick and the arm switch move, and which way; blocked by the radio
 *       plugged into the laptop, and read with rc-usb-check.
 */
inline constexpr UsbRadioMap FS_I6S_MAP{{UsbRadioInput{.code = ABS_X},
                                         UsbRadioInput{.code = ABS_Y},
                                         UsbRadioInput{.code = ABS_Z},
                                         UsbRadioInput{.code = ABS_RX},
                                         UsbRadioInput{.code = ABS_RY},
                                         UsbRadioInput{.code = ABS_RZ}}};

} // namespace quadrille::rc
