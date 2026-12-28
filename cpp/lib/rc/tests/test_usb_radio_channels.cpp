#include "rc/linux/usb_radio_channels.hpp"
#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_state.hpp"
#include "rc/linux/usb_switches.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/utilities/rc_scaling.hpp"

#include <linux/input-event-codes.h>

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>

namespace quadrille::rc
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the ranges and
    // the values of the axes of made-up joysticks, and the microseconds expected of them

    using Kind = UsbRadioInput::Kind;

    /** @brief The width of channel 1 when it is on ABS_X, at a value of a range */
    std::uint16_t widthOf(const UsbAxis &axis, bool isReversed = false)
    {
        UsbRadioMap map{};
        map.at(0) = {.kind = Kind::AXIS, .code = ABS_X, .isReversed = isReversed};
        UsbRadioState state;
        state.axes.at(ABS_X) = axis;
        return channelsOf(state, map).at(0);
    }

    /** @brief The width of channel 1 on ABS_X of a range of 0 to 254, with a travel */
    std::uint16_t widthOf(std::int32_t value, const UsbAxisTravel &travel, bool isReversed = false)
    {
        UsbRadioMap map{};
        map.at(0) = {.kind = Kind::AXIS, .code = ABS_X, .isReversed = isReversed, .travel = travel};
        UsbRadioState state;
        state.axes.at(ABS_X) = {.value = value, .min = 0, .max = 254};
        return channelsOf(state, map).at(0);
    }

    /** @brief The width of channel 1 when it is on BTN_TRIGGER, pressed or not */
    std::uint16_t widthOf(bool isPressed, bool isReversed)
    {
        UsbRadioMap map{};
        map.at(0) = {.kind = Kind::BUTTON, .code = BTN_TRIGGER, .isReversed = isReversed};
        UsbRadioState state;
        state.pressed.set(BTN_TRIGGER, isPressed);
        return channelsOf(state, map).at(0);
    }

    /** @brief The width of channel 1 on ABS_X, a stick of the gamepad, with a dead zone */
    std::uint16_t stickWidth(std::int32_t raw,
                             bool isReversed = false,
                             std::int32_t deadZone = XBOX_DEAD_ZONE)
    {
        UsbRadioMap map{};
        map.at(0) = {.kind = Kind::AXIS,
                     .code = ABS_X,
                     .isReversed = isReversed,
                     .travel = XBOX_STICK_TRAVEL,
                     .deadZone = deadZone};
        UsbRadioState state;
        state.axes.at(ABS_X) = {.value = raw, .min = -32768, .max = 32767};
        return channelsOf(state, map).at(0);
    }

    /** @brief The width of channel 1, a switch that BTN_TL plays, at a position */
    std::uint16_t widthOfSwitch(std::uint8_t positions, std::uint8_t position)
    {
        UsbRadioMap map{};
        map.at(0) = {.kind = Kind::SWITCH, .code = BTN_TL, .positions = positions};
        UsbSwitchPositions all{};
        all.at(0) = position;
        return channelsOf(UsbRadioState{}, map, all).at(0);
    }

    /** @brief What a device has, by the codes of its axes and of its buttons */
    UsbDeviceInputs inputsOf(std::initializer_list<std::size_t> axes,
                             std::initializer_list<std::size_t> buttons)
    {
        UsbDeviceInputs inputs;
        for (const std::size_t axis : axes)
        {
            inputs.axes.set(axis);
        }
        for (const std::size_t button : buttons)
        {
            inputs.buttons.set(button);
        }
        return inputs;
    }

    /** @brief The six axes of the FS-i6S, which gamepads have too */
    constexpr std::array<std::size_t, 6> SIX_AXES{ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ};

    /** @brief A joystick with the six axes of the radio, of the range that it declares, and one
     *         button */
    UsbDeviceInputs radioInputs()
    {
        UsbDeviceInputs inputs =
            inputsOf({ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ}, {BTN_JOYSTICK});
        for (const std::size_t axis : SIX_AXES)
        {
            inputs.ranges.at(axis) = {.min = 0, .max = 254};
        }
        return inputs;
    }

    /** @brief A gamepad: the six axes of the radio, of the ranges given, and a cross */
    UsbDeviceInputs gamepadInputs(const UsbAxisRange &sticks, const UsbAxisRange &triggers)
    {
        UsbDeviceInputs inputs =
            inputsOf({ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ, ABS_HAT0X, ABS_HAT0Y},
                     {BTN_SOUTH, BTN_EAST, BTN_Y, BTN_TL, BTN_TR, BTN_THUMBL, BTN_THUMBR});
        for (const std::size_t axis : {ABS_X, ABS_Y, ABS_RX, ABS_RY})
        {
            inputs.ranges.at(axis) = sticks;
        }
        for (const std::size_t axis : {ABS_Z, ABS_RZ})
        {
            inputs.ranges.at(axis) = triggers;
        }
        for (const std::size_t axis : {ABS_HAT0X, ABS_HAT0Y})
        {
            inputs.ranges.at(axis) = {.min = -1, .max = 1};
        }
        return inputs;
    }

    /** @brief A gamepad as those of the Xbox 360: its triggers have another range than those of the
     *         Xbox Series */
    UsbDeviceInputs xbox360Inputs()
    {
        return gamepadInputs({.min = -32768, .max = 32767}, {.min = 0, .max = 255});
    }

    /** @brief A gamepad as those of the Xbox Series */
    UsbDeviceInputs xboxSeriesInputs()
    {
        return gamepadInputs({.min = -32768, .max = 32767}, {.min = 0, .max = 1023});
    }

    /** @brief A gamepad as those of PlayStation: one count off the range of the radio */
    UsbDeviceInputs playStationInputs()
    {
        return gamepadInputs({.min = 0, .max = 255}, {.min = 0, .max = 255});
    }

    /** @brief The commands of the FS-i6S, its axes X, Y, Z, RX, RY and RZ at values of 0 to 254 */
    RcCommands commandsOfFsI6s(const std::array<std::int32_t, 6> &values)
    {
        UsbRadioState state;
        for (std::size_t index = 0; index < SIX_AXES.size(); ++index)
        {
            state.axes.at(SIX_AXES.at(index)) = {.value = values.at(index), .min = 0, .max = 254};
        }
        return scaling::commandsOf(channelsOf(state, FS_I6S_MAP));
    }

    /** @brief Where the axes of the gamepad are, with the ranges that it declares */
    struct GamepadAxes
    {
        std::int32_t leftX{};        ///< ABS_X
        std::int32_t leftY{};        ///< ABS_Y
        std::int32_t rightX{};       ///< ABS_RX
        std::int32_t rightY{};       ///< ABS_RY
        std::int32_t leftTrigger{};  ///< ABS_Z
        std::int32_t rightTrigger{}; ///< ABS_RZ
    };

    /** @brief The commands of the gamepad, its switches at some positions */
    RcCommands commandsOfXbox(const GamepadAxes &axes, const UsbSwitchPositions &positions)
    {
        const auto stick = [](std::int32_t value) {
            return UsbAxis{.value = value, .min = -32768, .max = 32767};
        };
        const auto trigger = [](std::int32_t value) {
            return UsbAxis{.value = value, .min = 0, .max = 1023};
        };
        UsbRadioState state;
        state.axes.at(ABS_X) = stick(axes.leftX);
        state.axes.at(ABS_Y) = stick(axes.leftY);
        state.axes.at(ABS_RX) = stick(axes.rightX);
        state.axes.at(ABS_RY) = stick(axes.rightY);
        state.axes.at(ABS_Z) = trigger(axes.leftTrigger);
        state.axes.at(ABS_RZ) = trigger(axes.rightTrigger);
        return scaling::commandsOf(channelsOf(state, XBOX_MAP, positions));
    }

    TEST(UsbRadioChannels, TheGamepadAtRestGivesNoCommand)
    {
        // Read on a gamepad at rest.
        const RcCommands commands =
            commandsOfXbox({.leftX = 494, .leftY = -973, .rightX = -1472, .rightY = -591}, {});

        EXPECT_FLOAT_EQ(commands.roll, 0.0F);
        EXPECT_FLOAT_EQ(commands.pitch, 0.0F);
        EXPECT_FLOAT_EQ(commands.yaw, 0.0F);
        EXPECT_FLOAT_EQ(commands.throttle, 0.0F);
        EXPECT_FALSE(commands.armed);
        EXPECT_FALSE(commands.angle);
    }

    TEST(UsbRadioChannels, TheGamepadAtItsEndsGivesFullCommands)
    {
        UsbSwitchPositions positions{};
        positions.at(4) = 1;
        positions.at(5) = 1;

        const RcCommands commands = commandsOfXbox(
            {.leftX = 32767, .rightX = 32767, .rightY = -32768, .rightTrigger = 1023},
            positions);

        EXPECT_FLOAT_EQ(commands.roll, 1.0F);
        EXPECT_FLOAT_EQ(commands.pitch, 1.0F);
        EXPECT_FLOAT_EQ(commands.yaw, 1.0F);
        EXPECT_FLOAT_EQ(commands.throttle, 1.0F);
        EXPECT_TRUE(commands.armed);
        EXPECT_TRUE(commands.angle);
    }

    TEST(UsbRadioChannels, TheFsI6sAtRestGivesNoCommand)
    {
        const RcCommands commands = commandsOfFsI6s({126, 127, 21, 127, 21, 21});

        EXPECT_FLOAT_EQ(commands.throttle, 0.0F);
        EXPECT_FALSE(commands.armed);
        EXPECT_NEAR(commands.roll, 0.0F, 0.01F);
        EXPECT_NEAR(commands.pitch, 0.0F, 0.01F);
        EXPECT_NEAR(commands.yaw, 0.0F, 0.01F);
    }

    TEST(UsbRadioChannels, TheFsI6sAtTheEndsReachedGivesFullCommands)
    {
        const RcCommands commands = commandsOfFsI6s({229, 230, 232, 231, 232, 21});

        EXPECT_FLOAT_EQ(commands.throttle, 1.0F);
        EXPECT_TRUE(commands.armed);
        EXPECT_GT(commands.roll, 0.95F);
        EXPECT_GT(commands.pitch, 0.95F);
        EXPECT_GT(commands.yaw, 0.95F);
    }

    TEST(UsbRadioChannels, TheSwitchesOfTheFsI6sInTheMiddleAreNotOn)
    {
        // The three positions of switch B, as measured; switch A goes through the middle.
        EXPECT_FALSE(commandsOfFsI6s({127, 127, 21, 127, 21, 21}).angle);
        EXPECT_FALSE(commandsOfFsI6s({127, 127, 21, 127, 21, 127}).angle);
        EXPECT_TRUE(commandsOfFsI6s({127, 127, 21, 127, 21, 232}).angle);
        EXPECT_FALSE(commandsOfFsI6s({127, 127, 21, 127, 127, 21}).armed);
        EXPECT_TRUE(commandsOfFsI6s({127, 127, 21, 127, 232, 21}).armed);
    }

    TEST(UsbRadioChannels, TheSticksOfTheFsI6sHaveNoDeadZone)
    {
        // The center of its travel, 21 to 232, is between 126 and 127.
        UsbRadioState below;
        UsbRadioState above;
        for (const std::size_t code : SIX_AXES)
        {
            below.axes.at(code) = {.value = 126, .min = 0, .max = 254};
            above.axes.at(code) = {.value = 127, .min = 0, .max = 254};
        }

        for (std::size_t stick = 0; stick < 4; ++stick)
        {
            EXPECT_EQ(channelsOf(below, FS_I6S_MAP).at(stick), 1498) << stick;
            EXPECT_EQ(channelsOf(above, FS_I6S_MAP).at(stick), 1502) << stick;
        }
    }

    TEST(UsbRadioChannels, AnAxisGoesFromItsRangeToTheOneOfAChannel)
    {
        EXPECT_EQ(widthOf({.value = 0, .min = 0, .max = 2047}), 1000);
        EXPECT_EQ(widthOf({.value = 2047, .min = 0, .max = 2047}), 2000);
        EXPECT_EQ(widthOf({.value = 128, .min = 0, .max = 255}), 1502);
        EXPECT_EQ(widthOf({.value = -32768, .min = -32768, .max = 32767}), 1000);
        EXPECT_EQ(widthOf({.value = 0, .min = -32768, .max = 32767}), 1500);
        EXPECT_EQ(widthOf({.value = 32767, .min = -32768, .max = 32767}), 2000);
    }

    TEST(UsbRadioChannels, TheWidestRangeDoesNotOverflow)
    {
        EXPECT_EQ(widthOf({.value = INT32_MIN, .min = INT32_MIN, .max = INT32_MAX}), 1000);
        EXPECT_EQ(widthOf({.value = 0, .min = INT32_MIN, .max = INT32_MAX}), 1500);
        EXPECT_EQ(widthOf({.value = INT32_MAX, .min = INT32_MIN, .max = INT32_MAX}), 2000);
    }

    TEST(UsbRadioChannels, AReversedAxisGoesTheOtherWay)
    {
        EXPECT_EQ(widthOf({.value = 0, .min = 0, .max = 2047}, true), 2000);
        EXPECT_EQ(widthOf({.value = 2047, .min = 0, .max = 2047}, true), 1000);
        EXPECT_EQ(widthOf({.value = 128, .min = 0, .max = 255}, true), 1498);
    }

    TEST(UsbRadioChannels, AValueOutOfItsRangeIsHeldAtTheNearestEnd)
    {
        EXPECT_EQ(widthOf({.value = -5, .min = 0, .max = 2047}), 1000);
        EXPECT_EQ(widthOf({.value = 3000, .min = 0, .max = 2047}), 2000);
        EXPECT_EQ(widthOf({.value = 3000, .min = 0, .max = 2047}, true), 1000);
    }

    TEST(UsbRadioChannels, AnAxisWithNoRangeIsAtTheLowEnd)
    {
        EXPECT_EQ(widthOf({.value = 7, .min = 7, .max = 7}), 1000);
        // Reversed too: an axis that tells nothing never arms.
        EXPECT_EQ(widthOf({.value = 7, .min = 7, .max = 7}, true), 1000);
    }

    TEST(UsbRadioChannels, ATravelTakesThePlaceOfTheRange)
    {
        constexpr UsbAxisTravel TRAVEL{.min = 21, .max = 232};
        EXPECT_EQ(widthOf(21, TRAVEL), 1000);
        EXPECT_EQ(widthOf(232, TRAVEL), 2000);
        EXPECT_EQ(widthOf(126, TRAVEL), 1498);
        EXPECT_EQ(widthOf(127, TRAVEL), 1502);
        EXPECT_EQ(widthOf(21, TRAVEL, true), 2000);
    }

    TEST(UsbRadioChannels, AValuePastItsTravelIsHeldAtItsEnd)
    {
        constexpr UsbAxisTravel TRAVEL{.min = 21, .max = 232};
        EXPECT_EQ(widthOf(0, TRAVEL), 1000);
        EXPECT_EQ(widthOf(254, TRAVEL), 2000);
        EXPECT_EQ(widthOf(0, TRAVEL, true), 2000);
    }

    TEST(UsbRadioChannels, ATravelEmptyOrUpsideDownIsAtTheLowEnd)
    {
        EXPECT_EQ(widthOf(126, {.min = 232, .max = 21}), 1000);
        EXPECT_EQ(widthOf(126, {.min = 232, .max = 21}, true), 1000);
        EXPECT_EQ(widthOf(126, {.min = 126, .max = 126}), 1000);
        EXPECT_EQ(widthOf(126, {.min = 126, .max = 126}, true), 1000);
    }

    TEST(UsbRadioChannels, AStickInItsDeadZoneIsAtTheCenter)
    {
        // The first four were read on a gamepad at rest.
        for (const std::int32_t raw : {494, -973, -1472, -591, 0, 3277, -3277})
        {
            EXPECT_EQ(stickWidth(raw), 1500) << raw;
            EXPECT_EQ(stickWidth(raw, true), 1500) << raw;
        }
    }

    /** @brief Check that a stick never moves its channel by more than a microsecond a raw value */
    void expectNoStep()
    {
        for (std::int32_t raw = -32768; raw < 32767; ++raw)
        {
            const int step = stickWidth(raw + 1) - stickWidth(raw);
            ASSERT_TRUE(step == 0 || step == 1) << raw;
        }
    }

    TEST(UsbRadioChannels, PastItsDeadZoneAStickGoesToItsEndWithNoStep)
    {
        EXPECT_EQ(stickWidth(-32768), 1000);
        EXPECT_EQ(stickWidth(-16384), 1278);
        EXPECT_EQ(stickWidth(3400), 1502);
        EXPECT_EQ(stickWidth(16384), 1722);
        EXPECT_EQ(stickWidth(32767), 2000);
        expectNoStep();
    }

    TEST(UsbRadioChannels, ADeadZoneAsWideAsTheTravelIsAlwaysAtTheCenter)
    {
        constexpr std::int32_t WHOLE{32768};
        EXPECT_EQ(stickWidth(-32768, false, WHOLE), 1500);
        EXPECT_EQ(stickWidth(32767, false, WHOLE), 1500);
    }

    TEST(UsbRadioChannels, ASwitchIsAtItsPosition)
    {
        EXPECT_EQ(widthOfSwitch(2, 0), 1000);
        EXPECT_EQ(widthOfSwitch(2, 1), 2000);
        EXPECT_EQ(widthOfSwitch(3, 0), 1000);
        EXPECT_EQ(widthOfSwitch(3, 1), 1500);
        EXPECT_EQ(widthOfSwitch(3, 2), 2000);
        // A map that is wrong never arms, and divides by nothing.
        EXPECT_EQ(widthOfSwitch(1, 0), 1000);
        EXPECT_EQ(widthOfSwitch(0, 0), 1000);
        // Nor does a position that the switch does not have.
        EXPECT_EQ(widthOfSwitch(2, 2), 1000);
    }

    TEST(UsbRadioChannels, AButtonHasNoTravel)
    {
        UsbRadioMap map{};
        map.at(0) = {.kind = Kind::BUTTON,
                     .code = BTN_TRIGGER,
                     .travel = UsbAxisTravel{.min = 1, .max = 0}};
        UsbRadioState state;
        state.pressed.set(BTN_TRIGGER);

        EXPECT_EQ(channelsOf(state, map).at(0), 2000);
    }

    TEST(UsbRadioChannels, AButtonIsAtOneEndOrTheOther)
    {
        EXPECT_EQ(widthOf(false, false), 1000);
        EXPECT_EQ(widthOf(true, false), 2000);
        EXPECT_EQ(widthOf(false, true), 2000);
        EXPECT_EQ(widthOf(true, true), 1000);
    }

    TEST(UsbRadioChannels, AChannelWithNoInputIsAtTheLowEnd)
    {
        UsbRadioState state;
        state.axes.at(ABS_X) = {.value = 2047, .min = 0, .max = 2047};
        state.pressed.set(BTN_TRIGGER);

        for (const std::uint16_t width : channelsOf(state, UsbRadioMap{}))
        {
            EXPECT_EQ(width, 1000);
        }
    }

    TEST(UsbRadioChannels, AnInputThatTheStateDoesNotHaveIsAtTheLowEnd)
    {
        UsbRadioMap map{};
        map.at(0) = {.kind = Kind::AXIS, .code = ABS_X};
        map.at(1) = {.kind = Kind::AXIS, .code = ABS_Y, .isReversed = true};
        // Codes past the last one of Linux.
        map.at(2) = {.kind = Kind::AXIS, .code = ABS_CNT, .isReversed = true};
        map.at(3) = {.kind = Kind::BUTTON, .code = KEY_CNT, .isReversed = true};

        for (const std::uint16_t width : channelsOf(UsbRadioState{}, map))
        {
            EXPECT_EQ(width, 1000);
        }
    }

    TEST(UsbRadioChannels, EachChannelTakesItsInput)
    {
        UsbRadioMap map{};
        map.at(0) = {.kind = Kind::AXIS, .code = ABS_RY};
        map.at(4) = {.kind = Kind::BUTTON, .code = BTN_THUMB};
        map.at(13) = {.kind = Kind::AXIS, .code = ABS_X, .isReversed = true};
        UsbRadioState state;
        state.axes.at(ABS_RY) = {.value = 25, .min = 0, .max = 100};
        state.axes.at(ABS_X) = {.value = 10, .min = 0, .max = 100};
        state.pressed.set(BTN_THUMB);

        const RcChannels channels = channelsOf(state, map);

        const RcChannels expected{1250,
                                  1000,
                                  1000,
                                  1000,
                                  2000,
                                  1000,
                                  1000,
                                  1000,
                                  1000,
                                  1000,
                                  1000,
                                  1000,
                                  1000,
                                  1900};
        EXPECT_EQ(channels, expected);
    }

    TEST(UsbRadioChannels, AJoystickWithTheInputsOfTheMapIsARadio)
    {
        EXPECT_TRUE(isRadio(radioInputs(), FS_I6S_MAP));
    }

    TEST(UsbRadioChannels, AGamepadIsNotTheFsI6s)
    {
        // They have each input of the radio, but their axes declare other ranges.
        EXPECT_FALSE(isRadio(xbox360Inputs(), FS_I6S_MAP));
        EXPECT_FALSE(isRadio(playStationInputs(), FS_I6S_MAP));
    }

    TEST(UsbRadioChannels, EachRadioFitsItsOwnMapOnly)
    {
        EXPECT_TRUE(isRadio(xboxSeriesInputs(), XBOX_MAP));
        EXPECT_FALSE(isRadio(xboxSeriesInputs(), FS_I6S_MAP));
        EXPECT_FALSE(isRadio(radioInputs(), XBOX_MAP));
        EXPECT_FALSE(isRadio(xbox360Inputs(), XBOX_MAP));
        EXPECT_FALSE(isRadio(playStationInputs(), XBOX_MAP));
        // The button that arms is asked for, as any input of the arm switch.
        UsbDeviceInputs inputs = xboxSeriesInputs();
        inputs.buttons.reset(BTN_TL);
        EXPECT_FALSE(isRadio(inputs, XBOX_MAP));
    }

    TEST(UsbRadioChannels, OneAxisOfAnotherRangeIsNotTheFsI6s)
    {
        for (const std::size_t axis : SIX_AXES)
        {
            SCOPED_TRACE(axis);
            UsbDeviceInputs inputs = radioInputs();
            inputs.ranges.at(axis) = {.min = 0, .max = 255};
            EXPECT_FALSE(isRadio(inputs, FS_I6S_MAP));
            inputs.ranges.at(axis) = {.min = 1, .max = 254};
            EXPECT_FALSE(isRadio(inputs, FS_I6S_MAP));
        }

        // An axis that is not in the map has the range that it wants.
        UsbDeviceInputs inputs = radioInputs();
        inputs.axes.set(ABS_THROTTLE);
        inputs.ranges.at(ABS_THROTTLE) = {.min = 0, .max = 255};
        EXPECT_TRUE(isRadio(inputs, FS_I6S_MAP));
    }

    TEST(UsbRadioChannels, AMapWithNoTravelTakesAnyRange)
    {
        UsbRadioMap map = FS_I6S_MAP;
        for (std::optional<UsbRadioInput> &input : map)
        {
            if (input.has_value())
            {
                input->travel.reset();
            }
        }

        EXPECT_TRUE(isRadio(radioInputs(), map));
        EXPECT_TRUE(isRadio(xbox360Inputs(), map));
        EXPECT_TRUE(isRadio(playStationInputs(), map));
        EXPECT_TRUE(isRadio(xbox360Inputs(), {}));

        // The travel of a button is ignored.
        map.at(4) = {.kind = Kind::BUTTON, .code = BTN_SOUTH, .travel = FS_I6S_TRAVEL};
        EXPECT_TRUE(isRadio(xbox360Inputs(), map));
    }

    TEST(UsbRadioChannels, ARadioHasFiveAxes)
    {
        EXPECT_TRUE(isRadio(inputsOf({ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY}, {BTN_JOYSTICK}), {}));
        EXPECT_FALSE(isRadio(inputsOf({ABS_X, ABS_Y, ABS_Z, ABS_RX}, {BTN_JOYSTICK}), {}));
    }

    TEST(UsbRadioChannels, ARadioHasAButtonOfAJoystickOrOfAGamepad)
    {
        UsbDeviceInputs inputs = radioInputs();
        inputs.buttons.reset();
        EXPECT_FALSE(isRadio(inputs, FS_I6S_MAP));

        // Those on either side are of other devices.
        inputs.buttons.set(BTN_JOYSTICK - 1);
        inputs.buttons.set(BTN_THUMBR + 1);
        EXPECT_FALSE(isRadio(inputs, FS_I6S_MAP));

        inputs.buttons.set(BTN_THUMBR);
        EXPECT_TRUE(isRadio(inputs, FS_I6S_MAP));
    }

    TEST(UsbRadioChannels, WhatIsTouchedIsNotARadio)
    {
        UsbDeviceInputs touched = radioInputs();
        touched.buttons.set(BTN_TOUCH);
        EXPECT_FALSE(isRadio(touched, FS_I6S_MAP));
        EXPECT_FALSE(isRadio(touched, {}));

        UsbDeviceInputs multitouch = radioInputs();
        multitouch.axes.set(ABS_MT_POSITION_X);
        EXPECT_FALSE(isRadio(multitouch, FS_I6S_MAP));
        EXPECT_FALSE(isRadio(multitouch, {}));
    }

    TEST(UsbRadioChannels, ARadioHasEachInputOfTheFirstFiveChannels)
    {
        for (const std::size_t missing : {ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY})
        {
            SCOPED_TRACE(missing);
            UsbDeviceInputs inputs = radioInputs();
            inputs.axes.reset(missing);
            // Five axes are left: only the map refuses it.
            EXPECT_TRUE(isRadio(inputs, {}));
            EXPECT_FALSE(isRadio(inputs, FS_I6S_MAP));
        }

        // The sixth channel is not used.
        UsbDeviceInputs inputs = radioInputs();
        inputs.axes.reset(ABS_RZ);
        EXPECT_TRUE(isRadio(inputs, FS_I6S_MAP));
    }

    TEST(UsbRadioChannels, ARadioHasTheButtonOfItsMap)
    {
        UsbRadioMap map = FS_I6S_MAP;
        map.at(4) = {.kind = Kind::BUTTON, .code = BTN_THUMB};
        UsbDeviceInputs inputs = radioInputs();
        EXPECT_FALSE(isRadio(inputs, map));

        inputs.buttons.set(BTN_THUMB);
        EXPECT_TRUE(isRadio(inputs, map));

        // Codes past the last one of Linux: no device has them.
        map.at(4) = {.kind = Kind::BUTTON, .code = KEY_CNT};
        EXPECT_FALSE(isRadio(inputs, map));
        map.at(4) = {.kind = Kind::AXIS, .code = ABS_CNT};
        EXPECT_FALSE(isRadio(inputs, map));
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::rc
