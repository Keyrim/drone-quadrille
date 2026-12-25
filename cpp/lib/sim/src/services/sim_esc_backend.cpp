#include "sim/services/sim_esc_backend.hpp"

#include "esc/constants/esc_timings.hpp"
#include "esc/models/esc_commands.hpp"
#include "sim/constants/step_link.hpp"

#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/timer.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <optional>
#include <utility>

namespace quadrille::sim
{

static_assert(esc::ESC_OUTPUTS == ROTORS, "the output n turns the rotor n - 1");

SimEscBackend::SimEscBackend(act::timer::AbsTimerManager &timers)
    : m_hold(timers, [this](act::timer::Timer::StartId /*start*/) { endHold(); })
{
}

void SimEscBackend::setMaxSpeed(double maxSpeed)
{
    m_maxSpeed = maxSpeed;
}

std::optional<std::array<double, ROTORS>> SimEscBackend::takeSpeeds()
{
    return std::exchange(m_speeds, std::nullopt);
}

void SimEscBackend::stop()
{
    m_hold.stop();
    m_speeds.reset();
    m_state = State::STOPPED;
}

SimEscBackend::StartResult SimEscBackend::start()
{
    // With no highest speed, only stops would leave.
    if (!std::isfinite(m_maxSpeed) || m_maxSpeed <= 0.0)
    {
        return StartResult::NO_OUTPUT;
    }
    if (m_state != State::IDLE)
    {
        return StartResult::BUSY;
    }
    m_state = State::STARTED;
    return StartResult::OK;
}

SimEscBackend::SendResult SimEscBackend::send(const esc::EscCommands &commands)
{
    if (m_state != State::STARTED)
    {
        return SendResult::FAILED;
    }
    std::ranges::transform(commands, m_speeds.emplace().begin(), [this](float command) {
        return static_cast<double>(command) * m_maxSpeed;
    });
    m_hold.startOnce(esc::COMMAND_HOLD);
    return SendResult::OK;
}

std::uint32_t SimEscBackend::silences() const
{
    return m_silences.load(std::memory_order_relaxed);
}

void SimEscBackend::endHold()
{
    // Never the call of an old start: what starts and stops the timer does not overlap this call.
    m_silences.fetch_add(1, std::memory_order_relaxed);
    m_speeds.emplace();
}

} // namespace quadrille::sim
