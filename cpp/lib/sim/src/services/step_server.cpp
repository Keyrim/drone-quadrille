#include "sim/services/step_server.hpp"

#include "sim/constants/step_link.hpp"
#include "sim/models/step_answer.hpp"
#include "sim/models/step_frame.hpp"
#include "sim/models/step_hello.hpp"
#include "sim/models/step_welcome.hpp"
#include "sim/services/abs_step_transport.hpp"
#include "sim/services/step_channel.hpp"
#include "sim/types/join_result.hpp"
#include "sim/types/step_frame_kind.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <utility>
#include <vector>

namespace quadrille::sim
{

StepServer::StepServer(std::vector<std::unique_ptr<AbsStepTransport>> transports,
                       std::chrono::nanoseconds answerTimeout,
                       std::function<bool(std::int32_t)> isHeld)
    : m_transports(std::move(transports)),
      m_answerTimeout(answerTimeout),
      m_isHeld(std::move(isHeld))
{
}

std::size_t StepServer::listen()
{
    std::size_t listening = 0;
    for (const auto &transport : m_transports)
    {
        if (transport->listen() == AbsStepTransport::ListenResult::OK)
        {
            ++listening;
        }
    }
    return listening;
}

StepServer::Wait StepServer::waitForAnswer(StepAnswer &answer)
{
    if (m_leftUntold)
    {
        m_leftUntold = false;
        return Wait::LEFT;
    }
    if (!m_drone)
    {
        return Wait::NOTHING;
    }
    if (!m_awaited)
    {
        return checkDrone();
    }

    const auto start = std::chrono::steady_clock::now();
    StepAnswer received;
    auto result = m_drone->receive(received, m_answerTimeout);
    while (result == StepChannel::ReceiveResult::TIMEOUT && m_isHeld(m_pid))
    {
        result = m_drone->receive(received, m_answerTimeout);
    }
    if (result == StepChannel::ReceiveResult::TIMEOUT)
    {
        end(StepFrameKind::TOO_LATE);
        return Wait::TOO_LATE;
    }
    if (result != StepChannel::ReceiveResult::OK || received.number != m_number)
    {
        m_drone.reset();
        return Wait::LEFT;
    }
    m_waited = std::chrono::steady_clock::now() - start;
    m_awaited = false;
    answer = received;
    return Wait::ANSWERED;
}

StepServer::Wait StepServer::checkDrone()
{
    StepAnswer unexpected;
    if (m_drone->receive(unexpected, std::chrono::nanoseconds::zero()) ==
        StepChannel::ReceiveResult::TIMEOUT)
    {
        return Wait::NOTHING;
    }
    m_drone.reset();
    return Wait::LEFT;
}

void StepServer::greet(std::chrono::nanoseconds time, std::chrono::nanoseconds step)
{
    takeVisitors();
    for (auto visitor = m_visitors.begin(); visitor != m_visitors.end();)
    {
        visitor = hear(*visitor, time, step) ? m_visitors.erase(visitor) : visitor + 1;
    }
}

void StepServer::takeVisitors()
{
    for (const auto &transport : m_transports)
    {
        if (auto channel = transport->accept())
        {
            m_visitors.push_back(
                {.channel = std::move(channel), .since = std::chrono::steady_clock::now()});
        }
    }
}

bool StepServer::hear(Visitor &visitor,
                      std::chrono::nanoseconds time,
                      std::chrono::nanoseconds step)
{
    StepHello hello;
    const auto result = visitor.channel->receive(hello, std::chrono::nanoseconds::zero());
    if (result == StepChannel::ReceiveResult::OK)
    {
        welcome(visitor, hello, time, step);
        return true;
    }
    return result != StepChannel::ReceiveResult::TIMEOUT ||
           std::chrono::steady_clock::now() - visitor.since >= m_answerTimeout;
}

void StepServer::welcome(Visitor &visitor,
                         const StepHello &hello,
                         std::chrono::nanoseconds time,
                         std::chrono::nanoseconds step)
{
    StepWelcome answer{.timeNs = time.count(), .stepNs = step.count()};
    if (hello.version != STEP_PROTOCOL_VERSION)
    {
        answer.result = JoinResult::OTHER_VERSION;
    }
    else if (m_drone)
    {
        answer.result = JoinResult::BUSY;
    }
    // A visitor refused, or gone, is dropped.
    if (visitor.channel->send(answer) == StepChannel::SendResult::OK &&
        answer.result == JoinResult::OK)
    {
        m_drone = std::move(visitor.channel);
        m_pid = hello.pid;
        m_number = 0;
        m_awaited = false;
        m_waited = std::chrono::nanoseconds::zero();
    }
}

void StepServer::sendStep(StepFrame frame)
{
    if (!m_drone)
    {
        return;
    }
    frame.kind = StepFrameKind::STEP;
    frame.number = ++m_number;
    frame.waitedNs = m_waited.count();
    // A frame that does not leave has no answer to wait for: the link ends.
    if (m_drone->send(frame) != StepChannel::SendResult::OK)
    {
        m_drone.reset();
        m_leftUntold = true;
        return;
    }
    m_awaited = true;
}

void StepServer::end(StepFrameKind reason)
{
    if (!m_drone)
    {
        return;
    }
    // Nothing to do when it does not leave: the channel says that the link ends.
    static_cast<void>(m_drone->send(StepFrame{.kind = reason, .number = m_number}));
    m_drone.reset();
}

bool StepServer::hasDrone() const
{
    return m_drone != nullptr;
}

} // namespace quadrille::sim
