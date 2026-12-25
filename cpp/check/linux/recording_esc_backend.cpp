#include "recording_esc_backend.hpp"

#include "esc/models/esc_commands.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "flight_record.hpp"

#include <act_timer/abs_timer_manager.hpp>

#include <algorithm>
#include <cstdint>
#include <vector>

namespace quadrille
{

RecordingEscBackend::RecordingEscBackend(esc::AbsEscBackend &backend,
                                         const act::timer::AbsTimerManager &logicalTimers,
                                         double maxSpeed)
    : m_backend(backend),
      m_logicalTimers(logicalTimers),
      m_maxSpeed(maxSpeed)
{
}

RecordingEscBackend::StartResult RecordingEscBackend::start()
{
    return m_backend.start();
}

RecordingEscBackend::SendResult RecordingEscBackend::send(const esc::EscCommands &commands)
{
    const SendResult result = m_backend.send(commands);
    if (result == SendResult::OK)
    {
        flight::MotorSpeeds asked{};
        std::ranges::transform(commands, asked.begin(), [this](float command) {
            return static_cast<double>(command) * m_maxSpeed;
        });
        m_commands.push_back({.time = m_logicalTimers.now(), .value = asked});
    }
    return result;
}

std::uint32_t RecordingEscBackend::silences() const
{
    return m_backend.silences();
}

const std::vector<flight::Timed<flight::MotorSpeeds>> &RecordingEscBackend::commands() const
{
    return m_commands;
}

} // namespace quadrille
