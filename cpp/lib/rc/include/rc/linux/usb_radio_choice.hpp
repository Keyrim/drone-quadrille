#pragma once

#include "rc/linux/abs_usb_radio_port.hpp"

#include <cstdint>
#include <functional>
#include <set>
#include <vector>

namespace quadrille::rc
{

/** @brief An event device of Linux */
struct UsbInputDevice
{
    unsigned event{};         ///< Its number in /dev/input
    std::uint64_t plugging{}; ///< The higher, the later it was plugged in; 0 when not known
};

/**
 * @brief Chooses the radio that is held among the devices plugged in: the last one plugged in that
 *        is a radio, and free
 *
 * It opens no device: what it is given tries one, and tells what came of it.
 *
 * While a radio is held, a device plugged in after it that is not a radio, or that another program
 * holds, is tried once, by the look that took the radio or by the first one after: to open a
 * joystick stops the caller for 50 ms.
 *
 * @note Not callable from two threads at once. It allocates: on the laptop only.
 */
class UsbRadioChoice
{
  public:
    /** @brief What came of a device tried */
    enum class Attempt : std::uint8_t
    {
        OK,      ///< It is a radio, and is held
        CLOSED,  ///< It may not be opened, or not yet
        REFUSED, ///< It is not a radio
        TAKEN    ///< It is a radio, and another program holds it
    };

    /** @brief Try to hold a device, and tell what came of it */
    using TryToHold = std::function<Attempt(const UsbInputDevice &)>;

    /**
     * @brief Choose among all the devices, those that chooseNewer() tries no more included; called
     *        when no radio is held
     * @param devices The devices plugged in, in any order
     * @param tryToHold Called for each device, from the last one plugged in, until it is OK
     * @return OK when a radio is held, TAKEN when there is one and none is free, else NONE
     */
    [[nodiscard]] AbsUsbRadioPort::OpenResult chooseAny(std::vector<UsbInputDevice> devices,
                                                        const TryToHold &tryToHold);

    /**
     * @brief Choose among the devices plugged in after the radio held; called while one is
     * @note A device REFUSED or TAKEN, by chooseAny() too, is tried no more, until it is plugged
     *       in again or chooseAny() is called. One that is CLOSED is: Linux gives the access to a
     *       device a little after the device appears.
     * @param devices The devices plugged in, in any order
     * @param tryToHold Called for each device to try, from the last one plugged in, until it is OK
     * @return OK when a newer radio is held, TAKEN when one was tried and none is free, else NONE
     */
    [[nodiscard]] AbsUsbRadioPort::OpenResult chooseNewer(std::vector<UsbInputDevice> devices,
                                                          const TryToHold &tryToHold);

  private:
    /**
     * @brief Try each device, from the last one plugged in, until it is OK, and set aside each one
     *        REFUSED or TAKEN
     * @param devices The devices to try, in any order
     * @param tryToHold Called for each
     * @return As chooseAny()
     */
    [[nodiscard]] AbsUsbRadioPort::OpenResult choose(std::vector<UsbInputDevice> devices,
                                                     const TryToHold &tryToHold);

    std::uint64_t m_held{0};            ///< When the radio held was plugged in
    std::set<std::uint64_t> m_setAside; ///< When those that are tried no more were plugged in
};

} // namespace quadrille::rc
