#pragma once

#include "rc/linux/abs_usb_radio_port.hpp"
#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_state.hpp"

#include <linux/input-event-codes.h>

#include <bitset>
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
     * @note The devices are tried in the order of their numbers. Opening a radio takes up to
     *       100 ms: the kernel waits when it starts to read a USB device, then the port waits for
     *       the first report of the radio.
     */
    [[nodiscard]] OpenResult open(const UsbRadioMap &map) override;

    /** @copydoc AbsUsbRadioPort::read */
    [[nodiscard]] std::optional<UsbRadioState> read() override;

    /** @copydoc AbsUsbRadioPort::name */
    [[nodiscard]] std::string_view name() const override;

  private:
    /** @brief Close the radio held, if any */
    void close();

    int m_device{-1};            ///< Of the radio held; -1 when none is
    std::bitset<ABS_CNT> m_axes; ///< The axes that it has
    std::string m_name;          ///< Its name
};

} // namespace quadrille::rc
