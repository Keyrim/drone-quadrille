#pragma once

#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_state.hpp"

#include <cstdint>
#include <optional>
#include <string_view>

namespace quadrille::rc
{

/** @brief A radio plugged in by USB, found among the devices of the laptop, held alone, and read */
class AbsUsbRadioPort
{
  public:
    /** @brief The outcome of open() */
    enum class OpenResult : std::uint8_t
    {
        OK,   ///< A radio is held: read() gives its state
        NONE, ///< No radio is there
        TAKEN ///< A radio was found, and none is free: another program holds it
    };

    /**
     * @brief Look for a radio, and hold the first one that is free: no other program can then read
     *        it, until it is gone or this program ends
     * @note A radio held before is closed first.
     * @param map The inputs that the radio must have, as isRadio() reads them
     * @return OK, or why no radio is held
     */
    [[nodiscard]] virtual OpenResult open(const UsbRadioMap &map) = 0;

    /**
     * @brief Read where the inputs of the radio held are
     * @return Its state; empty when the radio is gone, which is then closed, or when none is held
     */
    [[nodiscard]] virtual std::optional<UsbRadioState> read() = 0;

    /**
     * @brief Tell the name of the radio held, as its device gives it
     * @return The name, valid until the next call of open() or of read(); empty when none is held
     */
    [[nodiscard]] virtual std::string_view name() const = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsUsbRadioPort() = default;
};

} // namespace quadrille::rc
