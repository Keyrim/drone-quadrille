#include "rc/linux/usb_switches.hpp"

#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_state.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::rc
{

void UsbSwitches::restart()
{
    *this = {};
}

void UsbSwitches::update(const UsbRadioState &state, const UsbRadioMap &map)
{
    for (std::size_t index = 0; m_pressed.has_value() && index < map.size(); ++index)
    {
        const std::optional<UsbRadioInput> &input = map.at(index);
        if (!input.has_value() || input->kind != UsbRadioInput::Kind::SWITCH ||
            input->code >= state.pressed.size())
        {
            continue;
        }
        if (!m_pressed->test(input->code) && state.pressed.test(input->code))
        {
            std::uint8_t &position = m_positions.at(index);
            const unsigned next = position + 1U;
            // Back to the first after the last; a switch with no other position stays there.
            position = next < input->positions ? static_cast<std::uint8_t>(next) : 0;
        }
    }
    m_pressed = state.pressed;
}

const UsbSwitchPositions &UsbSwitches::positions() const
{
    return m_positions;
}

} // namespace quadrille::rc
