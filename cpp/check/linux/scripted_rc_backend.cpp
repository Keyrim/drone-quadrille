#include "scripted_rc_backend.hpp"

#include "rc/models/rc_backend_counters.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"
#include "scripted_flight.hpp"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>

#include <cstddef>
#include <span>
#include <vector>

namespace quadrille
{

ScriptedRcBackend::ScriptedRcBackend(time::Clocks clocks,
                                     std::span<const flight::FlightPhase> phases)
    : m_systemTimers(clocks.system),
      m_logicalTimers(clocks.logical),
      m_phases(phases),
      m_phaseEnd(clocks.logical, [this](act::timer::Timer::StartId /*start*/) { endPhase(); })
{
}

rc::AbsRcBackend::StartResult ScriptedRcBackend::start(rc::AbsRcBackendListener &listener)
{
    m_listener = &listener;
    m_beat.emplace(m_systemTimers, [this](act::timer::Timer::StartId /*start*/) {
        m_listener->onReceivedFromInterrupt();
    });
    m_beat->startPeriodic(BEAT);
    return StartResult::OK;
}

void ScriptedRcBackend::take()
{
    if (m_times.empty())
    {
        m_phaseEnd.startOnce(m_phases[m_phase].length);
    }
    noteTimes(m_phase + 1);
    ++m_frames;
    m_listener->onFrame(m_phases[m_phase].channels);
}

rc::RcBackendCounters ScriptedRcBackend::counters() const
{
    // Nothing but the frames: there is no line.
    rc::RcBackendCounters counters;
    counters.validFrames = m_frames;
    return counters;
}

void ScriptedRcBackend::stop()
{
    // Destroyed, and not stopped only: its destructor waits for the call in progress.
    m_beat.reset();
}

bool ScriptedRcBackend::isOver() const
{
    return m_isOver.load();
}

const std::vector<act::os::Clock::time_point> &ScriptedRcBackend::phaseTimes() const
{
    return m_times;
}

void ScriptedRcBackend::endPhase()
{
    if (m_phase + 1 == m_phases.size())
    {
        noteTimes(m_phases.size() + 1);
        m_isOver.store(true);
        return;
    }
    ++m_phase;
    m_phaseEnd.startOnce(m_phases[m_phase].length);
}

void ScriptedRcBackend::noteTimes(std::size_t count)
{
    while (m_times.size() < count)
    {
        m_times.push_back(m_logicalTimers.now());
    }
}

} // namespace quadrille
