#include "rc/linux/usb_radio_channels.hpp"

#include "rc/constants/rc_constants.hpp"
#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_state.hpp"
#include "rc/linux/usb_switches.hpp"
#include "rc/models/rc_channels.hpp"

#include <linux/input-event-codes.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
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

    /** @brief The width of a value of an axis that has a dead zone, not reversed; the travel is not
     *         empty */
    std::uint16_t widthOf(std::int32_t raw, const UsbAxisTravel &travel, std::int32_t deadZone)
    {
        constexpr std::int64_t HALF_WIDTHS{CHANNEL_MAX_US - CHANNEL_CENTER_US};
        // Twice each distance: the center of a travel may fall between two raw values.
        const std::int64_t range = std::int64_t{travel.max} - travel.min;
        const std::int64_t value{std::clamp(raw, travel.min, travel.max)};
        const std::int64_t offset = (2 * value) - (std::int64_t{travel.min} + travel.max);
        const std::int64_t zone = 2 * std::int64_t{deadZone};
        const std::int64_t distance = std::abs(offset);
        if (distance <= zone)
        {
            return CHANNEL_CENTER_US;
        }
        // The line starts from the edge of the zone, so that there is no step. It is not empty: the
        // distance, past the zone, is within the range.
        const std::int64_t line = range - zone;
        // To the nearest microsecond.
        const std::int64_t width = (((distance - zone) * HALF_WIDTHS) + (line / 2)) / line;
        return static_cast<std::uint16_t>(offset < 0 ? CHANNEL_CENTER_US - width
                                                     : CHANNEL_CENTER_US + width);
    }

    /** @brief The width of a switch at a position, not reversed; empty when it has less than two
     *         positions, or not this one */
    std::optional<std::uint16_t> widthOfSwitch(std::uint8_t positions, std::uint8_t position)
    {
        if (positions < 2 || position >= positions)
        {
            return std::nullopt;
        }
        constexpr unsigned WIDTHS{CHANNEL_MAX_US - CHANNEL_MIN_US};
        return static_cast<std::uint16_t>(CHANNEL_MIN_US + (WIDTHS * position / (positions - 1U)));
    }

    /** @brief Whether an input is a button, pressed or that plays a switch */
    bool isOnAButton(const UsbRadioInput &input)
    {
        return input.kind != UsbRadioInput::Kind::AXIS;
    }

    /**
     * @brief The width of an input, not reversed
     * @param state Where the inputs of the radio are
     * @param input The input
     * @param position The position of its switch, when it is one
     * @return The width; empty when the state does not have the input
     */
    std::optional<std::uint16_t> widthOf(const UsbRadioState &state,
                                         const UsbRadioInput &input,
                                         std::uint8_t position)
    {
        if (isOnAButton(input))
        {
            if (input.code >= state.pressed.size())
            {
                return std::nullopt;
            }
            if (input.kind == UsbRadioInput::Kind::SWITCH)
            {
                return widthOfSwitch(input.positions, position);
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
        return input.deadZone > 0 ? widthOf(axis->value, travel, input.deadZone)
                                  : widthOf(axis->value, travel);
    }

    /** @brief Whether a device has an input */
    bool hasInput(const UsbDeviceInputs &inputs, const UsbRadioInput &input)
    {
        if (isOnAButton(input))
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

RcChannels channelsOf(const UsbRadioState &state,
                      const UsbRadioMap &map,
                      const UsbSwitchPositions &positions)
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
        const std::optional<std::uint16_t> width = widthOf(state, *input, positions.at(index));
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
    // Read with the travel of the FS-i6S, a gamepad would arm by itself: a tremor of its right
    // stick would be the arm switch off, then on.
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
