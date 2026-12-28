#pragma once

#include "rc/linux/usb_radio_map.hpp"

#include <array>

namespace quadrille::rc
{

/** @brief A radio plugged in by USB that is known: its inputs, and what its silence means */
struct UsbRadioProfile
{
    UsbRadioMap map{}; ///< The input of each channel
    /** Whether it makes USB transfers while nothing moves: its silence is then a loss. Else it is
     *  lost once it is unplugged only */
    bool sendsWhileStill{true};
    /** Whether what Linux knows of it before its first report may be false: Linux would give a
     *  switch that is already on as off, then on */
    bool needsFirstReport{true};
};

/**
 * @brief The radios known: the FlySky FS-i6S, then the Xbox Series gamepad
 * @note The gamepad sends nothing while it is still: it made one transfer in 25 s, seen on the
 *       gamepad of the owner on 28 December 2026. It has no switch that stays on: what it does not
 *       tell before its first report is released.
 */
inline constexpr std::array<UsbRadioProfile, 2> USB_RADIO_PROFILES{
    {{.map = FS_I6S_MAP}, {.map = XBOX_MAP, .sendsWhileStill = false, .needsFirstReport = false}}};

} // namespace quadrille::rc
