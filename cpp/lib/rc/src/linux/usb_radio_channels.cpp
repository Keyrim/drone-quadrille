#include "rc/linux/usb_radio_channels.hpp"

#include "rc/constants/rc_constants.hpp"
#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_state.hpp"
#include "rc/models/rc_channels.hpp"

#include <linux/input-event-codes.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::rc
{

namespace
{

    /** @brief The fewest axes of a radio: the four sticks, and a switch */
    constexpr std::size_t FEWEST_AXES = 5;

    /** @brief The channels whose input a radio must have, as numbered on the radio. Not that of the
     *         mode: a radio without it flies in acro */
    constexpr std::array<std::size_t, 5> USED_CHANNELS{
        ROLL_CHANNEL, PITCH_CHANNEL, THROTTLE_CHANNEL, YAW_CHANNEL, ARM_CHANNEL};

    /** @brief The width of a value of an axis, not reversed; the travel is not empty */
    std::uint16_t widthOf(std::int32_t raw, const UsbAxisTravel &travel)
    {
        // On 64 bits: the range of an axis may be the whole of 32 bits.
        constexpr std::int64_t WIDTHS{CHANNEL_MAX_US - CHANNEL_MIN_US};
        const std::int64_t range = std::int64_t{travel.max} - travel.min;
        const std::int64_t value =
            std::int64_t{std::clamp(raw, travel.min, travel.max)} - travel.min;
        // To the nearest microsecond.
        return static_cast<std::uint16_t>(CHANNEL_MIN_US + ((value * WIDTHS + range / 2) / range));
    }

    /** @brief The width of an input, not reversed; empty when the state does not have it */
    std::optional<std::uint16_t> widthOf(const UsbRadioState &state, const UsbRadioInput &input)
    {
        if (input.kind == UsbRadioInput::Kind::BUTTON)
        {
            if (input.code >= state.pressed.size())
            {
                return std::nullopt;
            }
            return state.pressed.test(input.code) ? CHANNEL_MAX_US : CHANNEL_MIN_US;
        }
        if (input.code >= state.axes.size())
        {
            return std::nullopt;
        }
        const std::optional<UsbAxis> &axis = state.axes.at(input.code);
        if (!axis.has_value())
        {
            return std::nullopt;
        }
        const UsbAxisTravel travel =
            input.travel.value_or(UsbAxisTravel{.min = axis->min, .max = axis->max});
        if (travel.min >= travel.max)
        {
            return std::nullopt;
        }
        return widthOf(axis->value, travel);
    }

    /** @brief Whether a device has an input */
    bool hasInput(const UsbDeviceInputs &inputs, const UsbRadioInput &input)
    {
        if (input.kind == UsbRadioInput::Kind::BUTTON)
        {
            return input.code < inputs.buttons.size() && inputs.buttons.test(input.code);
        }
        return input.code < inputs.axes.size() && inputs.axes.test(input.code);
    }

    /** @brief Whether the map gives an axis of a device a travel measured on another range */
    bool isOfAnotherRange(const UsbDeviceInputs &inputs, const UsbRadioInput &input)
    {
        return input.kind == UsbRadioInput::Kind::AXIS && input.travel.has_value() &&
               hasInput(inputs, input) && inputs.ranges.at(input.code) != input.travel->range;
    }

    /** @brief Whether a device has a button of a joystick or of a gamepad */
    bool hasJoystickButton(const UsbDeviceInputs &inputs)
    {
        for (std::size_t code = BTN_JOYSTICK; code <= BTN_THUMBR; ++code)
        {
            if (inputs.buttons.test(code))
            {
                return true;
            }
        }
        return false;
    }

} // namespace

RcChannels channelsOf(const UsbRadioState &state, const UsbRadioMap &map)
{
    RcChannels channels{};
    // What tells nothing is at the low end: the arm switch off, the throttle down.
    channels.fill(CHANNEL_MIN_US);
    for (std::size_t index = 0; index < channels.size(); ++index)
    {
        const std::optional<UsbRadioInput> &input = map.at(index);
        if (!input.has_value())
        {
            continue;
        }
        const std::optional<std::uint16_t> width = widthOf(state, *input);
        if (width.has_value())
        {
            channels.at(index) =
                input->isReversed
                    ? static_cast<std::uint16_t>(CHANNEL_MIN_US + CHANNEL_MAX_US - *width)
                    : *width;
        }
    }
    return channels;
}

bool isRadio(const UsbDeviceInputs &inputs, const UsbRadioMap &map)
{
    // A touchpad and a touch screen have axes and buttons too.
    if (inputs.axes.count() < FEWEST_AXES || !hasJoystickButton(inputs) ||
        inputs.buttons.test(BTN_TOUCH) || inputs.axes.test(ABS_MT_POSITION_X))
    {
        return false;
    }
    // Read with the travel of the radio, a gamepad would arm by itself: a tremor of its right stick
    // would be the arm switch off, then on.
    if (std::ranges::any_of(map, [&inputs](const std::optional<UsbRadioInput> &input) {
            return input.has_value() && isOfAnotherRange(inputs, *input);
        }))
    {
        return false;
    }
    return std::ranges::all_of(USED_CHANNELS, [&inputs, &map](std::size_t channel) {
        const std::optional<UsbRadioInput> &input = map.at(channel - 1);
        return !input.has_value() || hasInput(inputs, *input);
    });
}

} // namespace quadrille::rc
