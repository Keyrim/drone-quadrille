#pragma once

#include "rc/linux/abs_usb_radio_port.hpp"
#include "rc/linux/usb_radio_choice.hpp"
#include "rc/linux/usb_radio_profile.hpp"
#include "rc/linux/usb_radio_state.hpp"

#include <linux/input-event-codes.h>

#include <bitset>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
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
 * WAITING until the radio reports something, when its profile asks for it. With another profile, it
 * gives that state at once, and hasReported() says that a button held may read as up in it. Linux
 * tells a report only when it changes that state: a radio whose inputs are all where Linux knew
 * them is silent until one moves.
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
     * @note The kernel sleeps for 50 ms in the opening of a USB device that no other program has
     *       open.
     */
    [[nodiscard]] OpenResult open(std::span<const UsbRadioProfile> profiles) override;

    /**
     * @copydoc AbsUsbRadioPort::openNewer
     * @note The same 50 ms, for each device that is tried.
     */
    [[nodiscard]] OpenResult openNewer(std::span<const UsbRadioProfile> profiles) override;

    /** @copydoc AbsUsbRadioPort::read */
    [[nodiscard]] ReadResult read(UsbRadioState &state) override;

    /** @copydoc AbsUsbRadioPort::hasReported */
    [[nodiscard]] bool hasReported() const override;

    /** @copydoc AbsUsbRadioPort::profile */
    [[nodiscard]] const UsbRadioProfile *profile() const override;

    /** @copydoc AbsUsbRadioPort::name */
    [[nodiscard]] std::string_view name() const override;

    /** @copydoc AbsUsbRadioPort::transfers */
    [[nodiscard]] std::optional<std::uint32_t> transfers() const override;

  private:
    /** @brief A radio that is held, and what is known of it */
    struct Radio
    {
        int device{-1};                          ///< Its device, open and held
        const UsbRadioProfile *profile{nullptr}; ///< The one that it fits
        bool hasReported{false};             ///< Whether it reported something since it was opened
        std::bitset<ABS_CNT> axes;           ///< The axes that it has
        std::string name;                    ///< Its name
        std::filesystem::path transfersFile; ///< Where Linux counts its transfers; empty with none
    };

    /**
     * @brief Open a device, and hold it when it is a radio, in the place of the one held
     * @note The one held before is freed only once the new one is held: with none, it goes on.
     * @param device The device
     * @param profiles The radios known
     * @return What came of it
     */
    [[nodiscard]] UsbRadioChoice::Attempt tryToHold(const UsbInputDevice &device,
                                                    std::span<const UsbRadioProfile> profiles);

    /** @brief Close the radio held, if any */
    void close();

    UsbRadioChoice m_choice;      ///< Which device is tried
    std::optional<Radio> m_radio; ///< The radio held; empty when none is
};

} // namespace quadrille::rc
