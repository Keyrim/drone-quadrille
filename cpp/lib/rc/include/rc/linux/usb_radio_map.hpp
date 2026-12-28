#pragma once

#include "rc/linux/usb_radio_state.hpp"
#include "rc/models/rc_channels.hpp"

#include <linux/input-event-codes.h>

#include <array>
#include <cstdint>
#include <optional>

namespace quadrille::rc
{

/**
 * @brief The raw values of an axis at the ends of its channel, when it does not go over the whole
 *        of the range that its device declares
 */
struct UsbAxisTravel
{
    std::int32_t min{}; ///< The raw value at CHANNEL_MIN_US
    std::int32_t max{}; ///< The raw value at CHANNEL_MAX_US; above min
    /** The range that the device declared when min and max were measured: they say nothing of a
     *  device that declares another one */
    UsbAxisRange range{};
};

/** @brief An input of a radio plugged in by USB, as Linux numbers those of a joystick */
struct UsbRadioInput
{
    /** @brief What an input is */
    enum class Kind : std::uint8_t
    {
        AXIS,   ///< An axis, which goes from one end of its range to the other
        BUTTON, ///< A button, pressed or not
        SWITCH  ///< A button that plays a switch: each press goes to its next position
    };

    Kind kind{Kind::AXIS};  ///< What it is
    std::uint16_t code{0};  ///< Its code in linux/input-event-codes.h: an ABS_, or a BTN_
    bool isReversed{false}; ///< Whether it goes the other way than its channel
    /** Of an axis: empty for the range that its device declares. Ignored for a button. */
    std::optional<UsbAxisTravel> travel{std::nullopt};
    /** Of an axis: how far from the center of its travel, in raw values and on each side, its
     *  channel stays at CHANNEL_CENTER_US; 0 for no dead zone */
    std::int32_t deadZone{0};
    std::uint8_t positions{2}; ///< Of a switch: 2 or 3, from CHANNEL_MIN_US to CHANNEL_MAX_US
};

/** @brief The input of each channel, channel 1 first (index 0); empty for a channel with none */
using UsbRadioMap = std::array<std::optional<UsbRadioInput>, CHANNEL_COUNT>;

/**
 * @brief The travel of each axis of the FlySky FS-i6S, which declares 0 to 254
 * @note Measured on 24 December 2026, the radio plugged into the laptop, read with rc-usb-check.
 */
inline constexpr UsbAxisTravel FS_I6S_TRAVEL{
    .min = 21, .max = 232, .range = {.min = 0, .max = 254}};

/**
 * @brief The inputs of the FlySky FS-i6S; the channels 7 to 14 have none
 * @note Measured on 24 and 28 December 2026, the radio plugged into the laptop, read with
 *       rc-usb-check: the input and the direction of each stick and of the switches A and B, and
 *       the travel, that of the throttle and of the switches, which the other sticks come close to.
 */
inline constexpr UsbRadioMap FS_I6S_MAP{{UsbRadioInput{.code = ABS_X, .travel = FS_I6S_TRAVEL},
                                         UsbRadioInput{.code = ABS_Y, .travel = FS_I6S_TRAVEL},
                                         UsbRadioInput{.code = ABS_Z, .travel = FS_I6S_TRAVEL},
                                         UsbRadioInput{.code = ABS_RX, .travel = FS_I6S_TRAVEL},
                                         UsbRadioInput{.code = ABS_RY, .travel = FS_I6S_TRAVEL},
                                         UsbRadioInput{.code = ABS_RZ, .travel = FS_I6S_TRAVEL}}};

/** @brief The travel of the sticks of the Xbox Series gamepad: the whole of the range declared */
inline constexpr UsbAxisTravel XBOX_STICK_TRAVEL{
    .min = -32768, .max = 32767, .range = {.min = -32768, .max = 32767}};

/** @brief The travel of the triggers of the Xbox Series gamepad: the whole of the range declared */
inline constexpr UsbAxisTravel XBOX_TRIGGER_TRAVEL{
    .min = 0, .max = 1023, .range = {.min = 0, .max = 1023}};

/** @brief The dead zone of the sticks of the Xbox Series gamepad: 10 % of the half of their travel,
 *         as they were read up to 1955 away from 0 when released */
inline constexpr std::int32_t XBOX_DEAD_ZONE{3277};

/**
 * @brief The inputs of the Xbox Series gamepad: the right stick for the roll and the pitch, the
 *        right trigger for the throttle, the left stick for the yaw, LB for the arm switch, Y for
 *        the mode switch; the channels 7 to 14 have none
 * @note Measured on 28 December 2026 on the gamepad of the owner, plugged into the laptop, read
 *       with rc-usb-check: the input, the direction and the range of each stick and of the trigger,
 *       the codes of the buttons, and where the sticks are when released.
 */
inline constexpr UsbRadioMap XBOX_MAP{
    {UsbRadioInput{.code = ABS_RX, .travel = XBOX_STICK_TRAVEL, .deadZone = XBOX_DEAD_ZONE},
     UsbRadioInput{.code = ABS_RY,
                   .isReversed = true,
                   .travel = XBOX_STICK_TRAVEL,
                   .deadZone = XBOX_DEAD_ZONE},
     UsbRadioInput{.code = ABS_RZ, .travel = XBOX_TRIGGER_TRAVEL},
     UsbRadioInput{.code = ABS_X, .travel = XBOX_STICK_TRAVEL, .deadZone = XBOX_DEAD_ZONE},
     UsbRadioInput{.kind = UsbRadioInput::Kind::SWITCH, .code = BTN_TL},
     UsbRadioInput{.kind = UsbRadioInput::Kind::SWITCH, .code = BTN_Y}}};

} // namespace quadrille::rc
