#include "rc/linux/usb_radio_choice.hpp"

#include "rc/linux/abs_usb_radio_port.hpp"

#include <algorithm>
#include <functional>
#include <utility>
#include <vector>

namespace quadrille::rc
{

using OpenResult = AbsUsbRadioPort::OpenResult;

OpenResult UsbRadioChoice::chooseAny(std::vector<UsbInputDevice> devices,
                                     const TryToHold &tryToHold)
{
    const OpenResult result = choose(std::move(devices), tryToHold);
    // All were tried whatever was set aside, and nothing is from now on.
    m_setAside.clear();
    return result;
}

OpenResult UsbRadioChoice::chooseNewer(std::vector<UsbInputDevice> devices,
                                       const TryToHold &tryToHold)
{
    std::erase_if(devices, [this](const UsbInputDevice &device) {
        return device.plugging <= m_held || m_setAside.contains(device.plugging);
    });
    return choose(std::move(devices), tryToHold);
}

OpenResult UsbRadioChoice::choose(std::vector<UsbInputDevice> devices, const TryToHold &tryToHold)
{
    std::ranges::stable_sort(devices, std::ranges::greater{}, &UsbInputDevice::plugging);
    bool isTaken = false;
    for (const UsbInputDevice &device : devices)
    {
        switch (tryToHold(device))
        {
            case Attempt::OK:
                m_held = device.plugging;
                return OpenResult::OK;
            case Attempt::CLOSED:
                break;
            case Attempt::REFUSED:
                m_setAside.insert(device.plugging);
                break;
            case Attempt::TAKEN:
                m_setAside.insert(device.plugging);
                isTaken = true;
                break;
        }
    }
    return isTaken ? OpenResult::TAKEN : OpenResult::NONE;
}

} // namespace quadrille::rc
