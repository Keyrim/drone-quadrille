#include "lockstep_driver.hpp"

#include "time/services/abs_wake_up_listener.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>

namespace sandbox
{

using quadrille::time::Duration;

LockstepClockDriver::LockstepClockDriver(std::string topic, int udpPort)
    : m_topic(std::move(topic)),
      m_id(static_cast<std::int64_t>(::getpid())),
      m_udpPort(udpPort)
{
}

LockstepClockDriver::~LockstepClockDriver()
{
    m_node.reset(); // no more step once the thread is gone
    m_udpStop = true;
    if (m_udpThread.joinable())
    {
        m_udpThread.join();
    }
    LockstepClockDriver::stop();
}

void LockstepClockDriver::udpReceive()
{
    while (!m_udpStop)
    {
        pollfd pfd{m_udp, POLLIN, 0};
        if (::poll(&pfd, 1, 100) <= 0)
        {
            continue;
        }
        std::int64_t buf[3];
        if (::recv(m_udp, buf, sizeof buf, 0) == static_cast<ssize_t>(sizeof buf))
        {
            onStepValues(buf[0], buf[1]);
        }
    }
}

bool LockstepClockDriver::init(std::chrono::milliseconds firstStepTimeout)
{
    if (m_udpPort != 0)
    {
        m_udp = ::socket(AF_INET, SOCK_DGRAM, 0);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<std::uint16_t>(m_udpPort));
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        // connect(): send() goes to the plugin, and only its datagrams are received.
        if (::connect(m_udp, reinterpret_cast<sockaddr *>(&addr), sizeof addr) != 0)
        {
            return false;
        }
        m_udpThread = std::thread{[this] { udpReceive(); }};
        ack(0); // registration
        std::unique_lock guard{m_mutex};
        return m_firstTime.wait_for(guard, firstStepTimeout, [this] { return m_hasTime; });
    }
    m_node.emplace();
    m_ackPub = m_node->Advertise<gz::msgs::Int64_V>(m_topic + "/ack");
    if (!m_node->Subscribe(m_topic, &LockstepClockDriver::onStep, this))
    {
        return false;
    }
    std::unique_lock guard{m_mutex};
    return m_firstTime.wait_for(guard, firstStepTimeout, [this] { return m_hasTime; });
}

LockstepClockDriver::StartResult LockstepClockDriver::start(quadrille::time::AbsWakeUpListener &listener)
{
    const std::scoped_lock guard{m_mutex};
    if (!m_thread.joinable())
    {
        m_stopping = false;
        m_thread = std::thread{[this, &listener] { run(listener); }};
    }
    return StartResult::OK;
}

void LockstepClockDriver::stop()
{
    {
        const std::scoped_lock guard{m_mutex};
        m_stopping = true;
    }
    m_wakeUp.notify_one();
    if (m_thread.joinable())
    {
        m_thread.join();
    }
}

Duration LockstepClockDriver::now() const
{
    return Duration{m_now.load()};
}

void LockstepClockDriver::wakeUpAt(std::optional<Duration> deadline)
{
    m_deadline = deadline;
    m_wakeUp.notify_one();
}

void LockstepClockDriver::lock()
{
    m_mutex.lock();
}

void LockstepClockDriver::unlock()
{
    m_mutex.unlock();
}

void LockstepClockDriver::onStep(const gz::msgs::Int64_V &msg)
{
    if (msg.data_size() < 3)
    {
        return;
    }
    onStepValues(msg.data(0), msg.data(1));
}

void LockstepClockDriver::onStepValues(std::int64_t seq, std::int64_t simNs)
{
    const auto sim = std::chrono::duration_cast<Duration>(std::chrono::nanoseconds{simNs});
    bool thread = false;
    {
        const std::scoped_lock guard{m_mutex};
        if (!m_hasTime || sim > now())
        {
            m_now.store(sim.count());
        }
        m_hasTime = true;
        m_stepSeq = seq;
        m_stepAt = std::chrono::steady_clock::now();
        thread = m_thread.joinable();
    }
    if (thread)
    {
        m_wakeUp.notify_one();
    }
    else
    {
        // Before start(): nobody to make the calls, ack right away so the world does not wait.
        ack(seq);
    }
    m_firstTime.notify_all();
}

void LockstepClockDriver::ack(std::int64_t seq)
{
    if (m_udp >= 0)
    {
        const std::int64_t buf[2] = {m_id, seq};
        (void)::send(m_udp, buf, sizeof buf, 0);
        return;
    }
    gz::msgs::Int64_V msg;
    msg.add_data(m_id);
    msg.add_data(seq);
    m_ackPub.Publish(msg);
}

void LockstepClockDriver::run(quadrille::time::AbsWakeUpListener &listener)
{
    std::unique_lock guard{m_mutex};
    while (!m_stopping)
    {
        if (m_deadline.has_value() && now() >= *m_deadline)
        {
            m_deadline.reset();
            guard.unlock();
            listener.onWakeUp();
            guard.lock();
            continue;
        }
        // Every call due at now() is made: ack the step that brought now().
        if (m_ackedSeq != m_stepSeq)
        {
            const auto seq = m_stepSeq;
            m_ackedSeq = seq;
            const auto stepAt = m_stepAt;
            guard.unlock();
            ack(seq);
            const auto t = std::chrono::steady_clock::now();
            const auto us = std::chrono::duration_cast<std::chrono::microseconds>(t - stepAt).count();
            ++m_acks;
            m_procSum += us;
            m_procMax = std::max<std::int64_t>(m_procMax, us);
            if (t - m_lastStats >= std::chrono::seconds{1})
            {
                std::fprintf(stderr, "  [drone] %lld acks, step->ack in drone mean %.1f us, max %lld us\n",
                             static_cast<long long>(m_acks), static_cast<double>(m_procSum) / m_acks,
                             static_cast<long long>(m_procMax));
                m_lastStats = t;
                m_acks = m_procSum = m_procMax = 0;
            }
            guard.lock();
            continue;
        }
        m_wakeUp.wait(guard);
    }
}

} // namespace sandbox
