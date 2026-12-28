#pragma once

#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_state.hpp"
#include "rc/models/rc_channels.hpp"

#include <linux/input-event-codes.h>

#include <array>
#include <bitset>
#include <cstdint>
#include <optional>

namespace quadrille::rc
{

/** @brief The position of the switch of each channel, channel 1 first (index 0); the first position
 *         is 0, where a channel with no switch stays */
using UsbSwitchPositions = std::array<std::uint8_t, CHANNEL_COUNT>;

/**
 * @brief The switches that the buttons of a radio plugged in by USB play: each press of a button
 *        goes to the next position of its switch, and after the last one, back to the first
 *
 * A press is a button up at one update and down at the next one: held, it moves its switch once,
 * and one that is already down at the first update of a radio is not a press.
 *
 * @note Not callable from two threads at once.
 */
class UsbSwitches
{
  public:
    /** @brief Forget the radio: each switch is at its first position, and a button that is down at
     *         the next update is not a press */
    void restart();

    /**
     * @brief Move each switch whose button was pressed since the last update; called at each frame,
     *        once the radio has reported something
     * @note Not before: Linux then gives a button held as up, and its first report would make a
     *       press of it.
     * @param state Where the inputs of the radio are
     * @param map The input of each channel; the same one until restart()
     */
    void update(const UsbRadioState &state, const UsbRadioMap &map);

    /** @return The position of each switch */
    [[nodiscard]] const UsbSwitchPositions &positions() const;

  private:
    /** @brief The buttons down at the last update; empty before the first one of a radio */
    std::optional<std::bitset<KEY_CNT>> m_pressed;
    UsbSwitchPositions m_positions{};
};

} // namespace quadrille::rc
