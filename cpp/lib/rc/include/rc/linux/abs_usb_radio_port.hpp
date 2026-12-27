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

    /** @brief The outcome of read() */
    enum class ReadResult : std::uint8_t
    {
        OK,      ///< The state is that of the radio
        WAITING, ///< The radio has reported nothing yet since it was opened: its state is not known
        GONE     ///< The radio is gone, and closed; or none is held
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
     * @brief Read where the inputs of the radio held are; it never waits for the radio
     * @param state Set to the state of the radio, only when it is OK
     * @return OK, or why there is no state
     */
    [[nodiscard]] virtual ReadResult read(UsbRadioState &state) = 0;

    /**
     * @brief Tell the name of the radio held, as its device gives it
     * @return The name, valid until the next call of open() or of read(); empty when none is held
     */
    [[nodiscard]] virtual std::string_view name() const = 0;

    /**
     * @brief Tell how many USB transfers the radio held has made since it was plugged in: more of
     *        them say that it still sends, which read() does not say
     * @return The count; none when no radio is held, or when it is not known
     */
    [[nodiscard]] virtual std::optional<std::uint32_t> transfers() const = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsUsbRadioPort() = default;
};

} // namespace quadrille::rc
