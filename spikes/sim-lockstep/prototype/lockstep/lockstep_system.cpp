// Sandbox: lockstep between Gazebo and the drone(s). Throwaway prototype.
//
// PostUpdate: once the step is done, publish [seq, simTime ns, dt ns] on <topic> (gz.msgs.Int64_V).
// PreUpdate:  before the next physics step, wait until every joined drone acked seq on
//             <topic>/ack (gz.msgs.Int64_V [droneId, seq]), at most <timeout_ms> real time.
// A drone joins with its first ack; a drone that misses the timeout is dropped (the world then
// runs free until it acks again). No drone joined: the world runs free.
//
// With <udp_port>: the same over UDP on 127.0.0.1 instead of gz-transport. A drone registers by
// sending [id, 0]; steps go to every address seen; the acks are read in PreUpdate itself (no
// thread hand-off on this side).
#include <gz/msgs/int64_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <map>
#include <mutex>
#include <string>

namespace quadrille_sandbox
{

using namespace std::chrono;

class Lockstep : public gz::sim::System,
                 public gz::sim::ISystemConfigure,
                 public gz::sim::ISystemPreUpdate,
                 public gz::sim::ISystemPostUpdate
{
  public:
    void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
    {
        if (sdf->HasElement("topic"))
            m_topic = sdf->Get<std::string>("topic");
        if (sdf->HasElement("timeout_ms"))
            m_timeout = milliseconds{sdf->Get<int>("timeout_ms")};
        if (sdf->HasElement("udp_port"))
        {
            const int port = sdf->Get<int>("udp_port");
            m_udp = ::socket(AF_INET, SOCK_DGRAM, 0);
            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_port = htons(static_cast<uint16_t>(port));
            addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            if (::bind(m_udp, reinterpret_cast<sockaddr *>(&addr), sizeof addr) != 0)
                std::fprintf(stderr, "[lockstep] bind udp %d failed\n", port);
            std::fprintf(stderr, "[lockstep] udp 127.0.0.1:%d, timeout %lld ms\n", port,
                         static_cast<long long>(m_timeout.count()));
            return;
        }
        m_pub = m_node.Advertise<gz::msgs::Int64_V>(m_topic);
        m_node.Subscribe(m_topic + "/ack", &Lockstep::onAck, this);
        std::fprintf(stderr, "[lockstep] topic %s, ack %s/ack, timeout %lld ms\n", m_topic.c_str(),
                     m_topic.c_str(), static_cast<long long>(m_timeout.count()));
    }

    void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override
    {
        if (m_udp >= 0)
            udpDrain();
        std::unique_lock lock{m_mutex};
        if (m_outstanding == 0)
            return;
        const auto t0 = steady_clock::now();
        bool ok = false;
        if (m_udp < 0)
            ok = m_cv.wait_for(lock, m_timeout, [this] { return allAcked(); });
        else
        {
            const auto deadline = t0 + m_timeout;
            while (!(ok = allAcked()))
            {
                const auto left = deadline - steady_clock::now();
                if (left <= nanoseconds::zero())
                    break;
                lock.unlock();
                pollfd pfd{m_udp, POLLIN, 0};
                const timespec ts{static_cast<time_t>(duration_cast<seconds>(left).count()),
                                  static_cast<long>((duration_cast<nanoseconds>(left) % seconds{1}).count())};
                if (::ppoll(&pfd, 1, &ts, nullptr) > 0)
                    udpDrain();
                lock.lock();
            }
        }
        const auto waited = duration_cast<microseconds>(steady_clock::now() - t0).count();
        if (!ok)
        {
            for (auto it = m_drones.begin(); it != m_drones.end();)
            {
                if (it->second < m_outstanding)
                {
                    std::fprintf(stderr, "[lockstep] drone %lld timed out at seq %lld: dropped\n",
                                 static_cast<long long>(it->first),
                                 static_cast<long long>(m_outstanding));
                    it = m_drones.erase(it);
                }
                else
                    ++it;
            }
        }
        m_outstanding = 0;
        ++m_waits;
        m_waitSum += waited;
        if (waited > m_waitMax)
            m_waitMax = waited;
        report();
    }

    void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &) override
    {
        if (info.paused)
            return;
        const auto sim = duration_cast<nanoseconds>(info.simTime).count();
        gz::msgs::Int64_V msg;
        std::int64_t seq = 0;
        {
            std::scoped_lock lock{m_mutex};
            if (sim <= m_lastSim)
                return;
            m_lastSim = sim;
            seq = ++m_seq;
            if (!m_drones.empty())
                m_outstanding = seq;
        }
        msg.add_data(seq);
        msg.add_data(sim);
        msg.add_data(duration_cast<nanoseconds>(info.dt).count());
        const auto t0 = steady_clock::now();
        if (m_udp >= 0)
        {
            const std::int64_t buf[3] = {seq, sim, duration_cast<nanoseconds>(info.dt).count()};
            std::scoped_lock lock{m_mutex};
            for (const auto &[id, addr] : m_addrs)
                ::sendto(m_udp, buf, sizeof buf, 0, reinterpret_cast<const sockaddr *>(&addr), sizeof addr);
        }
        else
            m_pub.Publish(msg);
        const auto us = duration_cast<microseconds>(steady_clock::now() - t0).count();
        std::scoped_lock lock{m_mutex};
        m_pubSum += us;
        ++m_pubs;
    }

  private:
    void onAck(const gz::msgs::Int64_V &msg)
    {
        if (msg.data_size() < 2)
            return;
        {
            std::scoped_lock lock{m_mutex};
            ackLocked(msg.data(0), msg.data(1));
        }
        m_cv.notify_all();
    }

    void ackLocked(std::int64_t id, std::int64_t seq)
    {
        // A drone that joins is waited for from the next step on: the step in flight may have
        // been sent before it was known.
        auto [it, inserted] = m_drones.try_emplace(id, std::max(seq, m_seq));
        if (inserted)
            std::fprintf(stderr, "[lockstep] drone %lld joined at seq %lld\n",
                         static_cast<long long>(id), static_cast<long long>(seq));
        else if (seq > it->second)
            it->second = seq;
    }

    // Read every datagram waiting, without blocking: [id, seq] acks (seq 0: registration).
    void udpDrain()
    {
        for (;;)
        {
            std::int64_t buf[2];
            sockaddr_in from{};
            socklen_t len = sizeof from;
            const auto n = ::recvfrom(m_udp, buf, sizeof buf, MSG_DONTWAIT,
                                      reinterpret_cast<sockaddr *>(&from), &len);
            if (n < 0)
                return;
            if (n != sizeof buf)
                continue;
            std::scoped_lock lock{m_mutex};
            m_addrs[buf[0]] = from;
            ackLocked(buf[0], buf[1]);
        }
    }

    bool allAcked() const
    {
        for (const auto &[id, seq] : m_drones)
            if (seq < m_outstanding)
                return false;
        return true;
    }

    // With the lock held: a line every real second.
    void report()
    {
        const auto now = steady_clock::now();
        if (now - m_lastReport < seconds{1})
            return;
        std::fprintf(stderr, "[lockstep] %zu drone(s), %llu waits, mean %.1f us, max %lld us;"
                     " publish mean %.1f us\n",
                     m_drones.size(), static_cast<unsigned long long>(m_waits),
                     m_waits ? static_cast<double>(m_waitSum) / m_waits : 0.0,
                     static_cast<long long>(m_waitMax),
                     m_pubs ? static_cast<double>(m_pubSum) / m_pubs : 0.0);
        m_pubs = 0;
        m_pubSum = 0;
        m_lastReport = now;
        m_waits = 0;
        m_waitSum = 0;
        m_waitMax = 0;
    }

  private:
    std::string m_topic{"/lockstep"};
    milliseconds m_timeout{1000};
    gz::transport::Node m_node;
    gz::transport::Node::Publisher m_pub;

    std::mutex m_mutex;
    std::condition_variable m_cv;
    std::map<std::int64_t, std::int64_t> m_drones; // id -> last acked seq
    int m_udp{-1};
    std::map<std::int64_t, sockaddr_in> m_addrs; // udp: id -> address, kept (a dropped drone may come back)
    std::int64_t m_seq{0};
    std::int64_t m_lastSim{-1};
    std::int64_t m_outstanding{0};

    steady_clock::time_point m_lastReport{};
    std::uint64_t m_waits{0};
    std::int64_t m_waitSum{0};
    std::int64_t m_waitMax{0};
    std::int64_t m_pubs{0};
    std::int64_t m_pubSum{0};
};

} // namespace quadrille_sandbox

GZ_ADD_PLUGIN(quadrille_sandbox::Lockstep, gz::sim::System, quadrille_sandbox::Lockstep::ISystemConfigure,
              quadrille_sandbox::Lockstep::ISystemPreUpdate, quadrille_sandbox::Lockstep::ISystemPostUpdate)
