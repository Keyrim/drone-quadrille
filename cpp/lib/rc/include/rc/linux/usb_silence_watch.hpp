#pragma once

#include <act_os/clock.hpp>

#include <chrono>
#include <cstdint>
#include <optional>

namespace quadrille::rc
{

/**
 * @brief Tells whether a radio plugged in by USB sends something, from the count of its transfers
 *
 * A radio that is on makes a transfer each 100 ms or so, its sticks still or not; switched off with
 * its cable plugged in, it makes none, and Linux goes on giving where its inputs last were.
 *
 * One transfer alone is not a radio that sends: a radio that is switched off, or that starts, makes
 * some, while where Linux knows its inputs is still old.
 *
 * @note Not callable from two threads at once.
 */
class UsbSilenceWatch
{
  public:
    /** @brief The time without a transfer after which a radio is silent: three transfers missed */
    static constexpr act::os::Clock::duration SILENCE{std::chrono::milliseconds{300}};
    /** @brief The transfers after which a radio sends, each less than SILENCE after the one before
     */
    static constexpr unsigned TRANSFERS_TO_SEND{3};

    /** @brief Forget the radio: the next one is silent until TRANSFERS_TO_SEND */
    void restart();

    /**
     * @brief Tell whether the radio sends; called at each beat
     * @note A transfer counts from the call that sees it. So a call that comes late, after a hiccup
     *       of the laptop, does not make silent a radio that went on sending.
     * @param transfers The count of the transfers of the radio; none when it is not known
     * @param now The time of the system clock
     * @return Whether it sends; always when the count is not known, as there is then nothing to
     *         tell it from
     */
    [[nodiscard]] bool isSending(std::optional<std::uint32_t> transfers,
                                 act::os::Clock::time_point now);

  private:
    std::optional<std::uint32_t> m_transfers;  ///< The last count; empty before the first one
    act::os::Clock::time_point m_lastTransfer; ///< When the count last changed, or was first seen
    unsigned m_inARow{0};    ///< The transfers seen, each less than SILENCE after the one before
    bool m_isSending{false}; ///< Whether the radio sends
};

} // namespace quadrille::rc
