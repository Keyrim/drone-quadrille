#pragma once

#include "rc/models/rc_backend_counters.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"
#include "scripted_flight.hpp"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/timer.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace quadrille
{

/**
 * @brief A radio that nobody holds: it plays the phases of a flight
 *
 * A timer of the system clock beats, as that of the radio plugged in by USB does, and tells the
 * listener that there is something to take. take(), in the thread of rc, gives a frame: the
 * channels of the phase that runs. The phases follow each other on the logical clock, the first one
 * from the first beat taken. Once over, the channels of the last one go on.
 */
class ScriptedRcBackend final : public rc::AbsRcBackend
{
  public:
    /** @brief The time between two frames: the one of iBUS */
    static constexpr act::os::Clock::duration BEAT{std::chrono::milliseconds{7}};

    /**
     * @brief Constructor
     * @param clocks The timer managers: the system clock gives the beat, the logical one the
     *        phases, whose calls come in the thread of rc, as in the steps of the simulation; they
     *        must outlive the backend
     * @param phases The phases, one at least; they must outlive the backend
     */
    ScriptedRcBackend(time::Clocks clocks, std::span<const flight::FlightPhase> phases);

    /**
     * @brief Start the beat; the first one comes after BEAT
     * @note Called once.
     * @param listener Told at each beat, from the thread of the timers, and of each frame; it must
     *        live until stop() returned
     * @return OK, always
     */
    [[nodiscard]] StartResult start(rc::AbsRcBackendListener &listener) override;

    /** @brief Give a frame; called in the thread of rc, once start() returned */
    void take() override;

    /** @copydoc rc::AbsRcBackend::counters */
    [[nodiscard]] rc::RcBackendCounters counters() const override;

    /**
     * @brief End the beat: once it returned, the timer tells the listener nothing more
     * @note Not from the thread of the timers, as it waits for the call in progress. The thread of
     *       rc is stopped before it, as the phases go on there.
     */
    void stop();

    /** @return Whether the last phase is over; from any thread */
    [[nodiscard]] bool isOver() const;

    /**
     * @brief Get when each phase was first given to rc, on the logical clock
     * @note Once the thread of rc is stopped.
     * @return The times of the phases given, in their order, then that of the end of the last one
     *         when it is over; a phase over before a beat was taken has the time of the next one
     */
    [[nodiscard]] const std::vector<act::os::Clock::time_point> &phaseTimes() const;

  private:
    /** @brief From the call of the timer: move on to the next phase, or note the end */
    void endPhase();

    /** @brief Give the time now to each of the first count times that has none yet */
    void noteTimes(std::size_t count);

  private:
    act::timer::AbsTimerManager &m_systemTimers;
    act::timer::AbsTimerManager &m_logicalTimers;
    std::span<const flight::FlightPhase> m_phases;
    rc::AbsRcBackendListener *m_listener{nullptr};

    // Of the thread of rc.
    std::size_t m_phase{0}; ///< The one that runs
    std::vector<act::os::Clock::time_point> m_times;
    std::uint32_t m_frames{0}; ///< The frames given

    std::atomic<bool> m_isOver{false};

    // Last: destroyed first, before what their calls use.
    act::timer::Timer m_phaseEnd;            ///< The end of the phase, on the logical clock
    std::optional<act::timer::Timer> m_beat; ///< Empty when the beat is not started, or ended
};

} // namespace quadrille
