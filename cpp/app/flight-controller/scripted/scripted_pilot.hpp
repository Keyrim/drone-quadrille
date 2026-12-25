#pragma once

#include "abs_sim_pilot.hpp"
#include "diag/services/logger.hpp"
#include "rc/linux/abs_rc_script_listener.hpp"
#include "rc/linux/rc_script_step.hpp"
#include "rc/linux/scripted_rc_backend.hpp"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <optional>
#include <span>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::rc
{
class AbsRcBackend;
} // namespace quadrille::rc

namespace quadrille
{

/**
 * @brief The pilot who plays a script, and tells in the logs, under `sequence`, where it is
 *
 * The script starts by itself, at the first beat of its radio. What look() waits for is on the
 * system clock, as it is for the ground, which runs on real time: a paused Gazebo does not hold it.
 */
class ScriptedPilot final : public AbsSimPilot, private rc::AbsRcScriptListener
{
  public:
    /** @brief How long the first configuration of telemetry is waited for, from the constructor */
    static constexpr act::os::Clock::duration CONFIGURATION_TIMEOUT{std::chrono::seconds{10}};
    /** @brief How long the last records are left to reach the ground, once the script is over */
    static constexpr act::os::Clock::duration LAST_RECORDS_TIME{std::chrono::seconds{1}};

    /**
     * @brief Constructor
     * @param clocks The timer managers; must outlive the pilot
     * @param diag The logs; must outlive the pilot
     * @param steps The script, one step at least; must outlive the pilot
     */
    ScriptedPilot(time::Clocks clocks,
                  diag::DiagManager &diag,
                  std::span<const rc::RcScriptStep> steps);

    /** @copydoc AbsSimPilot::radio */
    [[nodiscard]] rc::AbsRcBackend &radio() override;

    /** @copydoc AbsSimPilot::stop */
    void stop() override;

    /**
     * @brief Tell once that the flight is ready, when telemetry is configured, then wait for the
     *        end of the script
     * @note A script that is over before the flight is ready is no fault: LAST_RECORDS_TIME then
     *       starts once it is.
     * @param isConfigured Whether telemetry has applied a configuration of the ground
     * @return OVER once the flight is ready, and the script over, since LAST_RECORDS_TIME; FAILED
     *         when it is not ready after CONFIGURATION_TIMEOUT; GOES_ON otherwise
     */
    [[nodiscard]] Look look(bool isConfigured) override;

  private:
    /** @brief Log the step that starts, in the thread of rc */
    void onStepStarted(std::size_t step) override;

    /** @brief Log that the script is over, in the thread of rc */
    void onScriptOver() override;

    time::Clocks m_clocks;
    diag::Logger m_logger;
    std::span<const rc::RcScriptStep> m_steps;
    std::atomic<bool> m_isOver{false}; ///< Set by the thread of rc, read by look()

    // Of the thread of look().
    act::os::Clock::time_point m_madeAt;                    ///< On the system clock
    bool m_isReady{false};                                  ///< Whether it was told
    std::optional<act::os::Clock::time_point> m_overSeenAt; ///< On the system clock, once ready

    rc::ScriptedRcBackend m_radio;
};

} // namespace quadrille
