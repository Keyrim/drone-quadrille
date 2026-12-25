#include "scripted_pilot.hpp"

#include "abs_sim_pilot.hpp"
#include "diag/services/diag_manager.hpp"
#include "rc/linux/rc_script_step.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>

#include <chrono>
#include <cstddef>
#include <span>

namespace quadrille
{

namespace
{

    /** @brief The length of a whole script, in ms */
    long long lengthMsOf(std::span<const rc::RcScriptStep> steps)
    {
        act::os::Clock::duration length{};
        for (const rc::RcScriptStep &step : steps)
        {
            length += step.length;
        }
        return std::chrono::duration_cast<std::chrono::milliseconds>(length).count();
    }

} // namespace

ScriptedPilot::ScriptedPilot(time::Clocks clocks,
                             diag::DiagManager &diag,
                             std::span<const rc::RcScriptStep> steps)
    : m_clocks(clocks),
      m_logger(diag.createLogger("sequence")),
      m_steps(steps),
      m_madeAt(clocks.system.now()),
      m_radio(clocks.logical, steps, *this)
{
}

rc::AbsRcBackend &ScriptedPilot::radio()
{
    return m_radio;
}

void ScriptedPilot::stop()
{
    m_radio.stop();
}

AbsSimPilot::Look ScriptedPilot::look(bool isConfigured)
{
    const act::os::Clock::time_point now = m_clocks.system.now();
    if (!m_isReady && !isConfigured)
    {
        if (now - m_madeAt < CONFIGURATION_TIMEOUT)
        {
            return Look::GOES_ON;
        }
        m_logger.error()
            << "no configuration of the telemetry after "
            << std::chrono::duration_cast<std::chrono::seconds>(CONFIGURATION_TIMEOUT).count()
            << " s: is the backend started?";
        return Look::FAILED;
    }
    if (!m_isReady)
    {
        m_isReady = true;
        m_logger.info() << "ready: " << m_steps.size() << " steps, " << lengthMsOf(m_steps)
                        << " ms";
    }
    if (!m_isOver.load())
    {
        return Look::GOES_ON;
    }
    if (!m_overSeenAt.has_value())
    {
        m_overSeenAt = now;
    }
    return now - *m_overSeenAt < LAST_RECORDS_TIME ? Look::GOES_ON : Look::OVER;
}

void ScriptedPilot::onStepStarted(std::size_t step)
{
    m_logger.info() << "step " << step + 1 << '/' << m_steps.size() << ": " << m_steps[step].name;
}

void ScriptedPilot::onScriptOver()
{
    m_logger.info() << "over";
    m_isOver.store(true);
}

} // namespace quadrille
