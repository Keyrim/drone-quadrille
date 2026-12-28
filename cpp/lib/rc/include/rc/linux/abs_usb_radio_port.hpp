#pragma once

#include "rc/linux/usb_radio_profile.hpp"
#include "rc/linux/usb_radio_state.hpp"

#include <cstdint>
#include <optional>
#include <span>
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
        OK,      ///< The state is that of the radio, as far as hasReported() says
        WAITING, ///< The radio has reported nothing yet since it was opened, and its profile says
                 ///< that its state is not known before
        GONE     ///< The radio is gone, and closed; or none is held
    };

    /**
     * @brief Look for a radio, and hold the last one plugged in that is free: no other program can
     *        then read it, until it is gone or this program ends
     * @note A radio held before is closed first.
     * @param profiles The radios known: a device is a radio when it has the inputs of the map of
     *        one, as isRadio() reads them. They must outlive the hold
     * @return OK, or why no radio is held
     */
    [[nodiscard]] virtual OpenResult open(std::span<const UsbRadioProfile> profiles) = 0;

    /**
     * @brief Look for a radio plugged in after the one held, and hold it in its place
     * @note Called while a radio is held. The one held is freed only once the new one is held; when
     *       none is, it goes on, and what was refused or taken is not tried again as long as it is
     *       held.
     * @param profiles The radios known, as for open()
     * @return OK when a newer radio is held; else why none is, the one held before still held
     */
    [[nodiscard]] virtual OpenResult openNewer(std::span<const UsbRadioProfile> profiles) = 0;

    /**
     * @brief Read where the inputs of the radio held are; it never waits for the radio
     * @param state Set to the state of the radio, only when it is OK
     * @return OK, or why there is no state
     */
    [[nodiscard]] virtual ReadResult read(UsbRadioState &state) = 0;

    /**
     * @brief Tell whether the radio held had reported something, since it was opened, when read()
     *        last asked where its inputs are
     * @note Before that, a button held reads as up, whatever the profile says: the state that
     *       follows would make a press of it. A report that comes while read() runs is told at the
     *       next read().
     * @return Whether it had; false when none is held
     */
    [[nodiscard]] virtual bool hasReported() const = 0;

    /**
     * @brief Tell which radio is held
     * @return The first one that it fits, of the profiles given when it was looked for; null when
     *         none is held
     */
    [[nodiscard]] virtual const UsbRadioProfile *profile() const = 0;

    /**
     * @brief Tell the name of the radio held, as its device gives it
     * @return The name, valid until the next call of open(), of openNewer() or of read(); empty
     *         when none is held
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
