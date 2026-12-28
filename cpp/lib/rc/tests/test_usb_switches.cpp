#include "rc/linux/usb_switches.hpp"

#include "rc/constants/rc_constants.hpp"
#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_state.hpp"

#include <linux/input-event-codes.h>

#include <gtest/gtest.h>

#include <cstddef>
#include <initializer_list>

namespace quadrille::rc
{
namespace
{

    /** @brief The switches under test, and the buttons that play them */
    class Player
    {
      public:
        /** @param map The map of the radio whose buttons are pressed */
        explicit Player(const UsbRadioMap &map = XBOX_MAP)
            : m_map(map)
        {
        }

        /** @brief A frame with these buttons down, and no other */
        void frame(std::initializer_list<std::size_t> buttons)
        {
            UsbRadioState state;
            for (const std::size_t button : buttons)
            {
                state.pressed.set(button);
            }
            m_switches.update(state, m_map);
        }

        /** @brief A frame with a button down, then one with it up */
        void press(std::size_t button)
        {
            frame({button});
            frame({});
        }

        /** @brief Another radio is taken */
        void restart()
        {
            m_switches.restart();
        }

        /** @return The position of the switch of the arming */
        [[nodiscard]] unsigned arm() const
        {
            return m_switches.positions().at(ARM_CHANNEL - 1);
        }

        /** @return The position of the switch of the mode */
        [[nodiscard]] unsigned mode() const
        {
            return m_switches.positions().at(MODE_CHANNEL - 1);
        }

        /** @return The position of each switch */
        [[nodiscard]] const UsbSwitchPositions &positions() const
        {
            return m_switches.positions();
        }

      private:
        UsbRadioMap m_map;
        UsbSwitches m_switches;
    };

    /** @brief The map of the gamepad, but for its mode switch, which has 3 positions */
    UsbRadioMap threePositionsMap()
    {
        UsbRadioMap map = XBOX_MAP;
        map.at(MODE_CHANNEL -
               1) = {.kind = UsbRadioInput::Kind::SWITCH, .code = BTN_Y, .positions = 3};
        return map;
    }

    TEST(UsbSwitches, APressGoesToTheNextPositionThenBackToTheFirst)
    {
        Player player{threePositionsMap()};
        player.frame({});
        EXPECT_EQ(player.arm(), 0U);
        EXPECT_EQ(player.mode(), 0U);

        for (const unsigned expected : {1U, 0U, 1U})
        {
            player.press(BTN_TL);
            EXPECT_EQ(player.arm(), expected);
        }
        for (const unsigned expected : {1U, 2U, 0U, 1U})
        {
            player.press(BTN_Y);
            EXPECT_EQ(player.mode(), expected);
        }
    }

    TEST(UsbSwitches, AButtonHeldMovesOnce)
    {
        constexpr int FRAMES{100};
        Player player;
        player.frame({});

        for (int frame = 0; frame < FRAMES; ++frame)
        {
            player.frame({BTN_TL});
            ASSERT_EQ(player.arm(), 1U) << frame;
        }
    }

    TEST(UsbSwitches, AButtonDownFromTheStartIsNotAPress)
    {
        Player player;
        player.frame({BTN_TL});
        player.frame({BTN_TL});
        EXPECT_EQ(player.arm(), 0U);
        player.frame({});
        player.frame({BTN_TL});
        EXPECT_EQ(player.arm(), 1U);

        // Nor is one still down as another radio is taken.
        player.restart();
        player.frame({BTN_TL});
        player.frame({BTN_TL});
        EXPECT_EQ(player.arm(), 0U);
        player.frame({});
        player.frame({BTN_TL});
        EXPECT_EQ(player.arm(), 1U);
    }

    TEST(UsbSwitches, RestartGoesBackToTheFirstPosition)
    {
        Player player;
        player.frame({});
        player.press(BTN_TL);
        player.press(BTN_Y);
        ASSERT_EQ(player.arm(), 1U);
        ASSERT_EQ(player.mode(), 1U);

        player.restart();

        EXPECT_EQ(player.arm(), 0U);
        EXPECT_EQ(player.mode(), 0U);
    }

    TEST(UsbSwitches, EachSwitchHasItsOwnButton)
    {
        Player player;
        player.frame({});

        player.frame({BTN_TL, BTN_Y});

        UsbSwitchPositions expected{};
        expected.at(ARM_CHANNEL - 1) = 1;
        expected.at(MODE_CHANNEL - 1) = 1;
        EXPECT_EQ(player.positions(), expected);

        // A button that plays nothing moves nothing.
        player.press(BTN_SOUTH);
        EXPECT_EQ(player.positions(), expected);
    }

    TEST(UsbSwitches, AMapThatIsWrongMovesNothing)
    {
        UsbRadioMap map{};
        // A code past the last one of Linux, then switches with no other position to go to.
        map.at(0) = {.kind = UsbRadioInput::Kind::SWITCH, .code = KEY_CNT};
        map.at(1) = {.kind = UsbRadioInput::Kind::SWITCH, .code = BTN_TL, .positions = 1};
        map.at(2) = {.kind = UsbRadioInput::Kind::SWITCH, .code = BTN_TL, .positions = 0};
        Player player{map};
        player.frame({});

        player.press(BTN_TL);

        EXPECT_EQ(player.positions(), UsbSwitchPositions{});
    }

} // namespace
} // namespace quadrille::rc
