#pragma once

#include "rc/linux/rc_script_step.hpp"
#include "rc/models/rc_backend_counters.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"

#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/timer.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::rc
{

class AbsRcScriptListener;

/**
 * @brief The backend of a radio that nobody holds: it plays the steps of a script, a frame at each
 *        beat of the logical clock
 *
 * The script starts at the first beat, and each one moves it by BEAT: the same frames come at the
 * same logical times whatever the speed of that clock, and none while it stands. After the last
 * step, its end goes on.
 *
 * Two threads call it, which are one in the steps of the simulation:
 * - the thread of the logical timers, at each beat. The beat only counts itself, and tells the
 *   listener of start() that there is something to take;
 * - the thread of rc, in take(), which finds the place in the script from that count, tells the
 *   listener of the script, then gives the frame. rc also calls it when its timer of the loss, on
 *   the system clock, ends: there is always a frame to give, so the link is never lost, and as no
 *   beat came, the script does not move.
 */
class ScriptedRcBackend final : public AbsRcBackend
{
  public:
    /** @brief The time between two frames, on the logical clock: the one of iBUS */
    static constexpr act::os::Clock::duration BEAT{std::chrono::milliseconds{7}};

    /**
     * @brief Constructor
     * @param logicalTimers The logical clock, which gives the beat; it must outlive the backend
     * @param steps The script, one step at least; it must outlive the backend
     * @param listener Told where the script is, in the thread of rc; it must outlive the backend
     */
    ScriptedRcBackend(act::timer::AbsTimerManager &logicalTimers,
                      std::span<const RcScriptStep> steps,
                      AbsRcScriptListener &listener);

    /**
     * @brief Start the beat; the first one comes after BEAT
     * @note Called once.
     * @param listener Told at each beat, from the thread of the logical timers, and of each frame;
     *        it must outlive the backend, or live until stop() returned
     * @return OK, always
     */
    [[nodiscard]] StartResult start(AbsRcBackendListener &listener) override;

    /**
     * @brief Tell each step started since the last call, and the end of the script, then give the
     *        frame of the last beat; that of the start of the script before the first one
     * @note Called in the thread of rc, once start() returned.
     */
    void take() override;

    /** @copydoc AbsRcBackend::counters */
    [[nodiscard]] RcBackendCounters counters() const override;

    /**
     * @brief End the beat: once it returned, the timer tells the listener nothing more
     * @note Not from the thread of the logical timers, as it waits for the call in progress. When
     *       that thread is the one of the steps of the simulation, it is stopped before: its
     *       manager, an act::timer::ManualTimerManager, takes a timer destroyed during its call for
     *       a fault. It does nothing when there is no beat. A take() that the thread of rc still
     *       makes gives its frame: that thread is stopped before the listener is destroyed.
     */
    void stop();

  private:
    act::timer::AbsTimerManager &m_logicalTimers;
    std::span<const RcScriptStep> m_steps;
    AbsRcScriptListener &m_scriptListener;
    AbsRcBackendListener *m_listener{nullptr};

    std::atomic<std::uint32_t> m_beats{0}; ///< Counted by the thread of the timers, read by rc

    // Of the thread of rc.
    std::size_t m_toldSteps{0};           ///< The steps told: the last of them is the one that runs
    act::os::Clock::duration m_stepEnd{}; ///< Where that one ends, from the start of the script
    bool m_isOver{false};                 ///< Whether the end of the script was told
    std::uint32_t m_frames{0};            ///< The frames given

    // Last: destroyed first, waiting for its call in progress, before what the call uses.
    std::optional<act::timer::Timer> m_beat; ///< Empty when the beat is not started, or ended
};

} // namespace quadrille::rc
