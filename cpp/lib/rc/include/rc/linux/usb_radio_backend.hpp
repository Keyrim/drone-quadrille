#pragma once

#include "diag/services/logger.hpp"
#include "rc/linux/usb_radio_profile.hpp"
#include "rc/linux/usb_silence_watch.hpp"
#include "rc/linux/usb_switches.hpp"
#include "rc/models/rc_backend_counters.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/timer.hpp>

#include <chrono>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::rc
{

class AbsUsbRadioPort;

/**
 * @brief The backend of a radio plugged into the laptop by USB: a frame at each beat, made from
 *        where its inputs are
 *
 * A joystick sends something only when it moves: the backend does not wait for it, and a timer of
 * the system clock beats instead, so that a radio whose sticks are still is not lost. The timer
 * only tells the listener: the radio is looked for, held and read in take(), in the thread of rc.
 *
 * It knows several radios, each by its profile, and reads one: the last one plugged in that is
 * free. While one is held, it looks each RETRY for one plugged in after it, which takes its place.
 * Each time it takes a radio, it tells the listener that the source of the frames changes, and the
 * switches that its buttons play are back to their first position: only what is pressed after the
 * first report of that radio moves them.
 *
 * No radio, or one that another program holds, is not a failure: no frame is given, and the backend
 * looks for one again each RETRY. A radio held gives no frame either in two cases, when its profile
 * says so: it has reported nothing yet, as where its inputs are is not known until one moves; or it
 * sends nothing any more, as when it is switched off with its cable plugged in. It then stays held,
 * and its frames start again once it sends, as UsbSilenceWatch tells. The backend logs each change
 * once: no radio, a radio taken, found, silent, that sends again, gone.
 */
class UsbRadioBackend final : public AbsRcBackend
{
  public:
    /** @brief The time between two frames: the one of iBUS */
    static constexpr act::os::Clock::duration BEAT{std::chrono::milliseconds{7}};
    /** @brief The time between two looks for a radio, or for a newer one while one is held */
    static constexpr act::os::Clock::duration RETRY{std::chrono::seconds{1}};

    /**
     * @brief Constructor
     * @param clocks The timer managers: the system clock gives the beat; it must outlive the
     *        backend
     * @param diag The logs; must outlive the backend
     * @param port Where the radio is looked for; it must outlive the backend, and is used from the
     *        thread of rc only
     * @param profiles The radios known; they must outlive the backend
     */
    UsbRadioBackend(time::Clocks clocks,
                    diag::DiagManager &diag,
                    AbsUsbRadioPort &port,
                    std::span<const UsbRadioProfile> profiles = USB_RADIO_PROFILES);

    /**
     * @brief Start the beat; the first one comes after BEAT
     * @note Called once.
     * @param listener Told at each beat, from the thread of the timers, and of each frame; it must
     *        outlive the backend, or live until stop() returned
     * @return OK, always, with a radio or not
     */
    [[nodiscard]] StartResult start(AbsRcBackendListener &listener) override;

    /**
     * @brief Look for a radio, or for a newer one, if RETRY has passed, then give a frame if one is
     *        held and its state is true: it has reported something, and still sends, when its
     *        profile asks for it
     * @note Called in the thread of rc, once start() returned.
     */
    void take() override;

    /** @copydoc AbsRcBackend::counters */
    [[nodiscard]] RcBackendCounters counters() const override;

    /**
     * @brief End the beat: once it returned, the timer tells the listener nothing more
     * @note Not from the thread of the timers, as it waits for the call in progress; nor while
     *       start() runs. It does nothing when there is no beat. A take() that the thread of rc
     *       still makes gives its frame: that thread is stopped before the listener is destroyed.
     */
    void stop();

  private:
    /** @brief What the last look for a radio found, which is what was last logged */
    enum class Radio : std::uint8_t
    {
        UNKNOWN, ///< Not looked for yet
        NONE,    ///< None is there, or the one held is gone
        TAKEN,   ///< Another program holds it
        HELD     ///< Held, and read at each beat
    };

    /** @brief Look for a radio, or for a newer one than the one held, unless RETRY has not passed
     *         since the last look */
    void look();

    /** @brief Look for a radio while none is held, and log what changed */
    void lookForAny();

    /** @brief A radio was just taken: forget the one before, tell the listener, and log it */
    void onTaken();

    /**
     * @brief Tell whether the radio held still sends, and log when that changes
     * @note For a radio that sends while it is still only.
     * @return Whether it does
     */
    [[nodiscard]] bool isSending();

    act::timer::AbsTimerManager &m_timers; ///< The system clock
    diag::Logger m_logger;
    AbsUsbRadioPort &m_port;
    std::span<const UsbRadioProfile> m_profiles;
    AbsRcBackendListener *m_listener{nullptr};

    // Of the thread of rc.
    Radio m_radio{Radio::UNKNOWN};
    std::optional<act::os::Clock::time_point> m_lastLook; ///< Empty before the first one
    std::uint32_t m_frames{0};                            ///< The frames given
    UsbSilenceWatch m_silence;                            ///< Of the radio held
    UsbSwitches m_switches;                               ///< Those that its buttons play
    bool m_wasSending{false};   ///< Whether the radio held sent something at the last beat
    bool m_isSaidSilent{false}; ///< Whether the radio held was logged as silent

    // Last: destroyed first, waiting for its call in progress, before what the call uses.
    std::optional<act::timer::Timer> m_beat; ///< Empty when the beat is not started, or ended
};

} // namespace quadrille::rc
