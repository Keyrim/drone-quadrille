#include "rotor_watch.hpp"

#include "esc/models/esc_commands.hpp"
#include "sim/constants/gazebo_model.hpp"
#include "sim/utilities/time_of.hpp"

#include <act_os/clock.hpp>

#include <gz/msgs/model.pb.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <mutex>
#include <optional>
#include <string>

namespace quadrille
{

bool areStopped(const RotorSpeeds &speeds)
{
    return std::ranges::all_of(speeds, [](double speed) { return speed < STOPPED_BELOW; });
}

std::optional<RotorSpeeds> rotorSpeedsOf(const gz::msgs::Model &model)
{
    RotorSpeeds speeds{};
    std::size_t found = 0;
    for (std::size_t rotor = 0; rotor < esc::ESC_OUTPUTS; ++rotor)
    {
        const std::string name = "rotor_" + std::to_string(rotor) + "_joint";
        for (const gz::msgs::Joint &joint : model.joint())
        {
            if (joint.name() == name)
            {
                speeds.at(rotor) = std::fabs(joint.axis1().velocity()) * sim::ROTOR_SPEED_SLOWDOWN;
                ++found;
                break;
            }
        }
    }
    if (found != esc::ESC_OUTPUTS)
    {
        return std::nullopt;
    }
    return speeds;
}

void RotorWatch::onRotors(const gz::msgs::Model &model)
{
    const std::optional<RotorSpeeds> heard = rotorSpeedsOf(model);
    if (!heard.has_value())
    {
        return;
    }
    const RotorSpeeds &speeds = *heard;

    const std::scoped_lock guard{m_mutex};
    const act::os::Clock::time_point time = sim::timeOf(model.header().stamp());
    // A paused Gazebo goes on publishing, with the same time and the same speeds.
    const bool isNewTime = time > m_lastTime;
    m_last = speeds;
    m_lastTime = time;
    m_arrival = std::chrono::steady_clock::now();
    if (!areStopped(speeds))
    {
        m_stoppedSince.reset();
    }
    else if (!m_stoppedSince.has_value())
    {
        m_stoppedSince = time;
    }
    if (isNewTime && m_window.has_value())
    {
        for (std::size_t rotor = 0; rotor < esc::ESC_OUTPUTS; ++rotor)
        {
            double &lowest = m_window->lowest.at(rotor);
            double &highest = m_window->highest.at(rotor);
            lowest = m_window->count == 0 ? speeds.at(rotor) : std::min(lowest, speeds.at(rotor));
            highest = std::max(highest, speeds.at(rotor));
        }
        ++m_window->count;
    }
    m_heard.notify_all();
}

void RotorWatch::openWindow()
{
    const std::scoped_lock guard{m_mutex};
    m_window.emplace();
}

HeardSpeeds RotorWatch::closeWindow()
{
    const std::scoped_lock guard{m_mutex};
    const HeardSpeeds heard = m_window.value_or(HeardSpeeds{});
    m_window.reset();
    return heard;
}

bool RotorWatch::waitForSpeeds()
{
    std::unique_lock guard{m_mutex};
    return m_heard.wait_for(guard, SPEEDS_SILENCE, [this] { return m_arrival.has_value(); });
}

bool RotorWatch::isSilent() const
{
    const std::scoped_lock guard{m_mutex};
    return isSilentNow();
}

act::os::Clock::time_point RotorWatch::lastTime() const
{
    const std::scoped_lock guard{m_mutex};
    return m_lastTime;
}

StopResult RotorWatch::waitForStop(act::os::Clock::time_point from,
                                   RotorSpeeds &speeds,
                                   std::chrono::milliseconds &taken)
{
    using std::chrono::milliseconds;

    std::unique_lock guard{m_mutex};
    act::os::Clock::time_point seen = from;
    while (true)
    {
        const auto isLater = [this, &seen] { return m_lastTime > seen; };
        if (!m_heard.wait_for(guard, SPEEDS_SILENCE, isLater))
        {
            return isSilentNow() ? StopResult::SILENT : StopResult::PAUSED;
        }
        seen = m_lastTime;
        speeds = m_last;
        const act::os::Clock::duration after = m_stoppedSince.value_or(m_lastTime) - from;
        // The rotors may have been stopped before the stop was asked.
        taken = std::max(std::chrono::duration_cast<milliseconds>(after), milliseconds{0});
        if (after > STOP_TIME)
        {
            return StopResult::STILL_TURNING;
        }
        if (m_stoppedSince.has_value())
        {
            return StopResult::OK;
        }
    }
}

bool RotorWatch::isSilentNow() const
{
    return m_arrival.has_value() && std::chrono::steady_clock::now() - *m_arrival >= SPEEDS_SILENCE;
}

} // namespace quadrille
