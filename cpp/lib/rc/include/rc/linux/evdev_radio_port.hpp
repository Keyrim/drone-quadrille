#pragma once

#include "rc/linux/abs_usb_radio_port.hpp"
#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_state.hpp"

#include <linux/input-event-codes.h>

#include <bitset>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

namespace quadrille::rc
{

/**
 * @brief A radio plugged in by USB, read from its event device of Linux, /dev/input/event*
 *
 * A device that the user of the program may not open is skipped. A radio is held by the kernel for
 * this program: it is free again as soon as the program ends, whatever ends it.
 *
 * Linux keeps where the inputs of a device are from its reports. Before the first one, it gives
 * each axis of a radio just plugged in at 0, or the state it last knew, which may be old: an arm
 * switch that is on would read off, then on, a gesture that the pilot did not make. So read() is
 * WAITING until the radio reports something. Linux tells a report only when it changes that state:
 * a radio whose inputs are all where Linux knew them is silent until one moves.
 *
 * It logs nothing: its caller does, with what open() and read() return.
 *
 * @note Not callable from two threads at once. It allocates: on the laptop only.
 */
class EvdevRadioPort final : public AbsUsbRadioPort
{
  public:
    /** @brief Constructor; no radio is held */
    EvdevRadioPort() = default;

    /** @brief Close the radio held, which is then free */
    ~EvdevRadioPort();

    EvdevRadioPort(const EvdevRadioPort &) = delete;
    EvdevRadioPort(EvdevRadioPort &&) = delete;
    EvdevRadioPort &operator=(const EvdevRadioPort &) = delete;
    EvdevRadioPort &operator=(EvdevRadioPort &&) = delete;

  public:
    /**
     * @copydoc AbsUsbRadioPort::open
     * @note The devices are tried in the order of their numbers. The kernel sleeps for 50 ms in the
     *       opening of a USB device that no other program has open.
     */
    [[nodiscard]] OpenResult open(const UsbRadioMap &map) override;

    /** @copydoc AbsUsbRadioPort::read */
    [[nodiscard]] ReadResult read(UsbRadioState &state) override;

    /** @copydoc AbsUsbRadioPort::name */
    [[nodiscard]] std::string_view name() const override;

    /** @copydoc AbsUsbRadioPort::transfers */
    [[nodiscard]] std::optional<std::uint32_t> transfers() const override;

  private:
    /** @brief Close the radio held, if any */
    void close();

    int m_device{-1};                      ///< Of the radio held; -1 when none is
    bool m_hasReported{false};             ///< Whether it reported something since it was opened
    std::bitset<ABS_CNT> m_axes;           ///< The axes that it has
    std::string m_name;                    ///< Its name
    std::filesystem::path m_transfersFile; ///< Where Linux counts its transfers; empty with none
};

} // namespace quadrille::rc
