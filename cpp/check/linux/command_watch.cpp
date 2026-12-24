#include "command_watch.hpp"

#include "flight_record.hpp"

#include <act_timer/abs_timer_manager.hpp>

#include <gz/msgs/actuators.pb.h>

#include <algorithm>
#include <cstddef>
#include <mutex>
#include <vector>

namespace quadrille
{

CommandWatch::CommandWatch(const act::timer::AbsTimerManager &logicalTimers)
    : m_logicalTimers(logicalTimers)
{
}

void CommandWatch::onSpeeds(const gz::msgs::Actuators &speeds)
{
    flight::MotorSpeeds asked{};
    if (static_cast<std::size_t>(speeds.velocity_size()) != asked.size())
    {
        return;
    }
    std::ranges::copy(speeds.velocity(), asked.begin());

    const std::scoped_lock guard{m_mutex};
    if (!m_isStopped)
    {
        m_commands.push_back({.time = m_logicalTimers.now(), .value = asked});
    }
}

void CommandWatch::stop()
{
    const std::scoped_lock guard{m_mutex};
    m_isStopped = true;
}

std::vector<flight::Timed<flight::MotorSpeeds>> CommandWatch::commands() const
{
    const std::scoped_lock guard{m_mutex};
    return m_commands;
}

} // namespace quadrille
