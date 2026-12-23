#include "sim/services/sim_esc_backend.hpp"

#include "esc/constants/esc_timings.hpp"
#include "esc/models/esc_commands.hpp"

#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/timer.hpp>
#include <gz/msgs/actuators.pb.h>
#include <gz/transport/Node.hh>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <exception>
#include <utility>

namespace quadrille::sim
{

namespace
{

    /** @brief The four motors stopped */
    constexpr esc::EscCommands STOPS{};

} // namespace

SimEscBackend::SimEscBackend(act::timer::AbsTimerManager &timers)
    : m_hold(timers, [this](act::timer::Timer::StartId /*start*/) { endHold(); })
{
}

void SimEscBackend::setOutput(const gz::transport::Node::Publisher &publisher, double maxSpeed)
{
    m_publisher = publisher;
    m_maxSpeed = maxSpeed;
}

void SimEscBackend::stop()
{
    m_hold.stop();
    if (m_state == State::SENDING)
    {
        static_cast<void>(publish(STOPS));
    }
    m_state = State::STOPPED;
}

SimEscBackend::StartResult SimEscBackend::start()
{
    // With no highest speed, only stops would leave.
    if (!m_publisher.has_value() || !std::isfinite(m_maxSpeed) || m_maxSpeed <= 0.0)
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
    if (m_state != State::STARTED && m_state != State::SENDING)
    {
        return SendResult::FAILED;
    }
    const bool areStopsLost = std::exchange(m_areStopsLost, false);
    if (publish(commands) != SendResult::OK)
    {
        return SendResult::FAILED;
    }
    m_state = State::SENDING;
    m_hold.startOnce(esc::COMMAND_HOLD);
    return areStopsLost ? SendResult::FAILED : SendResult::OK;
}

std::uint32_t SimEscBackend::silences() const
{
    return m_silences.load(std::memory_order_relaxed);
}

void SimEscBackend::endHold()
{
    // Never the call of an old start: what starts and stops the timer does not overlap this call.
    m_silences.fetch_add(1, std::memory_order_relaxed);
    m_areStopsLost = publish(STOPS) != SendResult::OK;
}

SimEscBackend::SendResult SimEscBackend::publish(const esc::EscCommands &commands)
{
    if (!m_publisher.has_value())
    {
        return SendResult::FAILED;
    }
    // gz-transport may throw (CPP-5): turned into a failure.
    try
    {
        gz::msgs::Actuators speeds;
        for (const float command : commands)
        {
            speeds.add_velocity(static_cast<double>(command) * m_maxSpeed);
        }
        return m_publisher->Publish(speeds) ? SendResult::OK : SendResult::FAILED;
    }
    catch (const std::exception &)
    {
        return SendResult::FAILED;
    }
}

} // namespace quadrille::sim
