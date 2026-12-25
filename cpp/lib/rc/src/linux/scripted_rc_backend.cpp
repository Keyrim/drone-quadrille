#include "rc/linux/scripted_rc_backend.hpp"

#include "rc/linux/abs_rc_script_listener.hpp"
#include "rc/linux/rc_script_step.hpp"
#include "rc/models/rc_backend_counters.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"

#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/timer.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::rc
{

namespace
{

    /** @brief The channels of a step, some time after its start; those of its end once it is over
     */
    RcChannels channelsAt(const RcScriptStep &step, act::os::Clock::duration elapsed)
    {
        if (elapsed >= step.length)
        {
            return step.end;
        }
        const std::int64_t length = step.length.count();
        const std::int64_t done = elapsed.count();
        RcChannels channels{};
        for (std::size_t i = 0; i < channels.size(); ++i)
        {
            // To the nearest microsecond.
            channels.at(i) = static_cast<std::uint16_t>(
                (step.start.at(i) * (length - done) + step.end.at(i) * done + length / 2) / length);
        }
        return channels;
    }

} // namespace

ScriptedRcBackend::ScriptedRcBackend(act::timer::AbsTimerManager &logicalTimers,
                                     std::span<const RcScriptStep> steps,
                                     AbsRcScriptListener &listener)
    : m_logicalTimers(logicalTimers),
      m_steps(steps),
      m_scriptListener(listener)
{
}

AbsRcBackend::StartResult ScriptedRcBackend::start(AbsRcBackendListener &listener)
{
    m_listener = &listener;
    m_beat.emplace(m_logicalTimers, [this](act::timer::Timer::StartId /*start*/) {
        // Before the listener is told, which may take at once.
        ++m_beats;
        m_listener->onReceivedFromInterrupt();
    });
    m_beat->startPeriodic(BEAT);
    return StartResult::OK;
}

void ScriptedRcBackend::take()
{
    // The beats and not the calls of take(), which rc makes for its timer of the loss too; and no
    // time read (CPP-22). The first beat is the start of the script.
    const std::uint32_t beats = m_beats.load();
    const act::os::Clock::duration place = BEAT * (beats == 0 ? 0 : beats - 1);

    while (m_toldSteps < m_steps.size() && place >= m_stepEnd)
    {
        m_scriptListener.onStepStarted(m_toldSteps);
        m_stepEnd += m_steps[m_toldSteps].length;
        ++m_toldSteps;
    }
    if (place >= m_stepEnd && !m_isOver)
    {
        m_isOver = true;
        m_scriptListener.onScriptOver();
    }

    const RcScriptStep &step = m_steps[m_toldSteps - 1];
    ++m_frames;
    m_listener->onFrame(channelsAt(step, place - (m_stepEnd - step.length)));
}

RcBackendCounters ScriptedRcBackend::counters() const
{
    // Nothing but the frames: there is no line.
    RcBackendCounters counters;
    counters.validFrames = m_frames;
    return counters;
}

void ScriptedRcBackend::stop()
{
    // Destroyed, and not stopped only: its destructor waits for the call in progress.
    m_beat.reset();
}

} // namespace quadrille::rc
