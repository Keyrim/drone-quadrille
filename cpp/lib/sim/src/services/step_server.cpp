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
#include <memory>
#include <utility>
#include <vector>

namespace quadrille::sim
{

StepServer::StepServer(std::unique_ptr<AbsStepTransport> transport,
                       std::chrono::nanoseconds answerTimeout)
    : m_transport(std::move(transport)),
      m_answerTimeout(answerTimeout)
{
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
    const auto result = m_drone->receive(received, m_answerTimeout);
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
    takeVisitor();
    for (auto visitor = m_visitors.begin(); visitor != m_visitors.end();)
    {
        visitor = hear(*visitor, time, step) == HearResult::SILENT ? visitor + 1
                                                                   : m_visitors.erase(visitor);
    }
}

void StepServer::takeVisitor()
{
    if (auto channel = m_transport->accept())
    {
        m_visitors.push_back(
            {.channel = std::move(channel), .since = std::chrono::steady_clock::now()});
    }
}

StepServer::HearResult StepServer::hear(Visitor &visitor,
                                        std::chrono::nanoseconds time,
                                        std::chrono::nanoseconds step)
{
    StepHello hello;
    switch (visitor.channel->receive(hello, std::chrono::nanoseconds::zero()))
    {
        case StepChannel::ReceiveResult::OK:
            welcome(visitor, hello, time, step);
            return HearResult::OK;
        case StepChannel::ReceiveResult::TIMEOUT:
            return std::chrono::steady_clock::now() - visitor.since < m_answerTimeout
                       ? HearResult::SILENT
                       : HearResult::LOST;
        case StepChannel::ReceiveResult::CLOSED:
        case StepChannel::ReceiveResult::FAILED:
            break;
    }
    return HearResult::LOST;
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
