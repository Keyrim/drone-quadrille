#include "sim/services/sim_manager.hpp"

#include "baro/services/abs_baro_backend.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_backend.hpp"
#include "services/exact_state_telemetry.hpp"
#include "sim/constants/sim_timings.hpp"
#include "sim/models/sim_config.hpp"
#include "sim/models/step_answer.hpp"
#include "sim/models/step_frame.hpp"
#include "sim/models/step_hello.hpp"
#include "sim/models/step_welcome.hpp"
#include "sim/models/sticks.hpp"
#include "sim/services/abs_step_queue.hpp"
#include "sim/services/abs_step_transport.hpp"
#include "sim/services/step_channel.hpp"
#include "sim/services/unix_step_transport.hpp"
#include "sim/types/join_result.hpp"
#include "sim/types/link_state.hpp"
#include "sim/types/step_frame_kind.hpp"
#include "sim/utilities/step_socket_name.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <system_error>
#include <thread>
#include <utility>

namespace quadrille::sim
{

namespace
{

    /** @brief A simulated time of the link, in ns, as a time of the logical clock, cut to its
     *         microseconds */
    act::os::Clock::time_point timeOf(std::int64_t timeNs)
    {
        return act::os::Clock::time_point{
            std::chrono::duration_cast<act::os::Clock::duration>(std::chrono::nanoseconds{timeNs})};
    }

    /** @brief A vector of the link, whose axes and units are those of the components */
    imu::Vector3 toVector3(const std::array<float, 3> &vector)
    {
        return {.x = vector[0], .y = vector[1], .z = vector[2]};
    }

} // namespace

SimManager::SimManager(SimConfig config)
    : m_config(std::move(config))
{
    m_escBackend.setMaxSpeed(m_config.maxRotorSpeed);
}

SimManager::~SimManager()
{
    stop();
}

bool SimManager::init()
{
    const auto limit = std::chrono::steady_clock::now() + m_config.gazeboTimeout;
    LinkState state = join();
    while (state == LinkState::NO_GAZEBO && std::chrono::steady_clock::now() < limit)
    {
        std::this_thread::sleep_for(CONNECT_PERIOD);
        state = join();
    }
    // Before the thread, which may tell the end of the link at once.
    m_linkState = state;
    if (state != LinkState::JOINED)
    {
        return false;
    }
    // std::thread throws when the OS cannot make a thread (CPP-5): turned into a failure.
    try
    {
        m_thread = std::thread{[this] { run(); }};
    }
    catch (const std::system_error &)
    {
        m_channel.reset();
        m_linkState = LinkState::FAILED;
        return false;
    }
    return true;
}

act::timer::AbsTimerManager &SimManager::logicalTimers()
{
    return m_logicalTimers;
}

imu::AbsImuBackend &SimManager::imuBackend()
{
    return m_imuBackend;
}

baro::AbsBaroBackend &SimManager::baroBackend()
{
    return m_baroBackend;
}

esc::AbsEscBackend &SimManager::escBackend()
{
    return m_escBackend;
}

void SimManager::setSticks(const Sticks &sticks)
{
    // The mutex is held by the step, or by the emptying of the queues, that calls this.
    m_sticks = sticks;
}

void SimManager::startTelemetry(telemetry::TelemetryNode &parent)
{
    const std::scoped_lock guard{m_mutex};
    m_exactState = std::make_unique<ExactStateTelemetry>(parent);
}

void SimManager::startSteps(std::initializer_list<std::reference_wrapper<AbsStepQueue>> queues)
{
    const std::scoped_lock guard{m_mutex};
    m_queues = queues;
    m_areStepsStarted = true;
}

std::uint32_t SimManager::missingSamples() const
{
    return m_missingSamples.load(std::memory_order_relaxed);
}

LinkState SimManager::linkState() const
{
    return m_linkState;
}

std::int64_t SimManager::lastWaitNs() const
{
    return m_lastWaitNs.load(std::memory_order_relaxed);
}

void SimManager::stop()
{
    // The thread sees it within IDLE_PERIOD, or once its step is done.
    m_isStopping = true;
    if (m_thread.joinable())
    {
        m_thread.join();
    }
    m_escBackend.stop();
    // Nothing publishes any more, and the tree of telemetry may go before this.
    m_exactState.reset();
    m_channel.reset();
    // Why the link ended before stays known.
    LinkState joined = LinkState::JOINED;
    m_linkState.compare_exchange_strong(joined, LinkState::NOT_JOINED);
}

LinkState SimManager::join()
{
    std::unique_ptr<StepChannel> channel;
    switch (UnixStepTransport{stepSocketNameOf(m_config.drone)}.connect(channel))
    {
        case AbsStepTransport::ConnectResult::OK:
            break;
        case AbsStepTransport::ConnectResult::NO_GAZEBO:
            return LinkState::NO_GAZEBO;
        case AbsStepTransport::ConnectResult::FAILED:
            return LinkState::FAILED;
    }

    // A hello that does not leave has no answer.
    static_cast<void>(channel->send(StepHello{}));
    StepWelcome welcome;
    switch (channel->receive(welcome, WELCOME_TIMEOUT))
    {
        case StepChannel::ReceiveResult::OK:
            break;
        case StepChannel::ReceiveResult::TIMEOUT:
        case StepChannel::ReceiveResult::CLOSED:
            return LinkState::NO_GAZEBO;
        case StepChannel::ReceiveResult::FAILED:
            return LinkState::FAILED;
    }

    switch (welcome.result)
    {
        case JoinResult::OK:
            break;
        case JoinResult::BUSY:
            return LinkState::BUSY;
        case JoinResult::OTHER_VERSION:
            return LinkState::OTHER_VERSION;
    }
    if (std::chrono::nanoseconds{welcome.stepNs} != IMU_PERIOD)
    {
        return LinkState::WRONG_STEP;
    }
    // The logical clock is known before anything is armed on it.
    m_logicalTimers.setNow(timeOf(welcome.timeNs));
    m_channel = std::move(channel);
    return LinkState::JOINED;
}

void SimManager::run()
{
    while (!m_isStopping)
    {
        const LinkState state = takeNext();
        if (state != LinkState::JOINED)
        {
            m_linkState = state;
            return;
        }
    }
}

LinkState SimManager::takeNext()
{
    StepFrame frame;
    switch (m_channel->receive(frame, IDLE_PERIOD))
    {
        case StepChannel::ReceiveResult::OK:
            return takeFrame(frame);
        case StepChannel::ReceiveResult::TIMEOUT:
        {
            // As when Gazebo is paused: what another thread posts does not wait for it.
            const std::scoped_lock guard{m_mutex};
            emptyQueues();
            return LinkState::JOINED;
        }
        case StepChannel::ReceiveResult::CLOSED:
            return LinkState::GAZEBO_GONE;
        case StepChannel::ReceiveResult::FAILED:
            break;
    }
    return LinkState::FAILED;
}

LinkState SimManager::takeFrame(const StepFrame &frame)
{
    switch (frame.kind)
    {
        case StepFrameKind::STEP:
            break;
        case StepFrameKind::WORLD_RESET:
            return LinkState::WORLD_RESET;
        case StepFrameKind::TOO_LATE:
            return LinkState::TOO_LATE;
    }

    m_lastWaitNs.store(frame.waitedNs, std::memory_order_relaxed);
    StepAnswer answer{.number = frame.number};
    {
        const std::scoped_lock guard{m_mutex};
        runStep(frame);
        if (const auto speeds = m_escBackend.takeSpeeds())
        {
            answer.hasSpeeds = true;
            answer.speeds = *speeds;
        }
        answer.sticks = m_sticks;
    }
    // When Gazebo is gone, the next receive() tells it, after the reason that it may have given.
    return m_channel->send(answer) == StepChannel::SendResult::FAILED ? LinkState::FAILED
                                                                      : LinkState::JOINED;
}

void SimManager::runStep(const StepFrame &frame)
{
    const act::os::Clock::time_point time = timeOf(frame.timeNs);
    if (time < m_logicalTimers.now())
    {
        return;
    }
    if (time > m_logicalTimers.now())
    {
        // The calls of the timers run here, with the lock held.
        m_logicalTimers.advance(time - m_logicalTimers.now());
    }
    if (!m_areStepsStarted)
    {
        return;
    }
    if (!m_isFirstMeasureTaken)
    {
        // The managers start before their first measure, which they would miss otherwise: what
        // their init() posted is handled first.
        m_isFirstMeasureTaken = true;
        emptyQueues();
    }

    // The field and the pressure before the sample, whose read takes the field.
    if (frame.hasField)
    {
        m_imuBackend.giveField(toVector3(frame.field));
    }
    if (frame.hasPressure)
    {
        m_baroBackend.givePressure(frame.pressure);
    }
    countMissing(time);
    m_imuBackend.giveSample({.angularRate = toVector3(frame.angularRate),
                             .acceleration = toVector3(frame.acceleration)});
    if (m_exactState != nullptr)
    {
        // At the time of the sample, which is that of the estimate made from it.
        m_exactState->publish(time, frame.exact);
    }
    emptyQueues();
}

void SimManager::countMissing(act::os::Clock::time_point time)
{
    if (m_lastSample.has_value() && time > *m_lastSample)
    {
        // To the nearest: a step of the physics is not always a whole number of microseconds.
        const auto periods = (time - *m_lastSample + (IMU_PERIOD / 2)) / IMU_PERIOD;
        if (periods > 1)
        {
            m_missingSamples.fetch_add(static_cast<std::uint32_t>(periods - 1),
                                       std::memory_order_relaxed);
        }
    }
    m_lastSample = time;
}

void SimManager::emptyQueues()
{
    bool hasHandled = true;
    while (hasHandled)
    {
        hasHandled = false;
        for (AbsStepQueue &queue : m_queues)
        {
            hasHandled = queue.runUntilIdle() || hasHandled;
        }
    }
}

} // namespace quadrille::sim
