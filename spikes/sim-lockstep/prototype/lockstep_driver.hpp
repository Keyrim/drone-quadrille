// Sandbox: the logical clock driven by the lockstep plugin (lockstep/), with an ack per step.
// Throwaway prototype, a variant of lib/sim's GazeboClockDriver + SimManager.
#pragma once

#include "time/services/abs_clock_driver.hpp"
#include "time/types/clocks.hpp"

#include <gz/msgs/int64_v.pb.h>
#include <gz/transport/Node.hh>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace sandbox
{

/**
 * The time moves only on a step message of the plugin. Once the thread has made every call due
 * at that time (ClockService::onWakeUp returned and no deadline is reached), it acks the step.
 */
class LockstepClockDriver : public quadrille::time::AbsClockDriver
{
  public:
    /** udpPort 0: gz-transport on topic; else UDP to the plugin on 127.0.0.1:udpPort */
    explicit LockstepClockDriver(std::string topic = "/lockstep", int udpPort = 0);
    ~LockstepClockDriver() override;

    /** Subscribe and wait for the first step; false if none came in time */
    bool init(std::chrono::milliseconds firstStepTimeout);

    StartResult start(quadrille::time::AbsWakeUpListener &listener) override;
    void stop() override;
    quadrille::time::Duration now() const override;
    void wakeUpAt(std::optional<quadrille::time::Duration> deadline) override;
    void lock() override;
    void unlock() override;

    std::int64_t droneId() const { return m_id; }

  private:
    void onStep(const gz::msgs::Int64_V &msg);
    void onStepValues(std::int64_t seq, std::int64_t simNs);
    void udpReceive();
    void run(quadrille::time::AbsWakeUpListener &listener);
    void ack(std::int64_t seq);

  private:
    std::string m_topic;
    std::int64_t m_id;
    std::atomic<quadrille::time::Duration::rep> m_now{0};
    std::mutex m_mutex;
    std::condition_variable m_wakeUp;
    std::condition_variable m_firstTime;
    bool m_hasTime{false};
    std::int64_t m_stepSeq{0};  // last step received
    std::int64_t m_ackedSeq{0}; // last step acked
    std::optional<quadrille::time::Duration> m_deadline;
    bool m_stopping{false};
    std::thread m_thread;
    std::chrono::steady_clock::time_point m_stepAt{}; // when the last step came
    std::int64_t m_acks{0}, m_procSum{0}, m_procMax{0};  // step -> ack, in the drone, us
    std::chrono::steady_clock::time_point m_lastStats{};
    std::optional<gz::transport::Node> m_node;
    gz::transport::Node::Publisher m_ackPub;
    int m_udpPort;
    int m_udp{-1};
    std::atomic<bool> m_udpStop{false};
    std::thread m_udpThread;
};

} // namespace sandbox
