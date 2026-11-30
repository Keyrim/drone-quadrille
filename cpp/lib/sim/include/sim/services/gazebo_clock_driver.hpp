#pragma once

#include "time/services/abs_clock_driver.hpp"
#include "time/types/clocks.hpp"

#include <act_foundation/services/abs_service.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <thread>

namespace quadrille::sim
{

/**
 * @brief The driver of the logical clock on the simulation platform: the simulated time of
 *        Gazebo, and a thread that makes the calls once it reaches their deadlines
 * @note The time moves only when Gazebo gives a later one: paused, it stands still and nothing
 *       is called; accelerated, the calls come as fast as the simulated time moves
 *       (docs/specs/context.md, QG-2).
 */
class GazeboClockDriver : public act::foundation::AbsService, public time::AbsClockDriver
{
  public:
    /** @brief Constructor; the time is unknown until Gazebo gives one */
    GazeboClockDriver() = default;

    /**
     * @brief Destructor; stops the thread
     * @note Never called from a call made by the thread.
     */
    ~GazeboClockDriver() override;

  public:
    /**
     * @brief Nothing to prepare: the thread starts with start()
     * @return true
     */
    bool init() override;

    [[nodiscard]] StartResult start(time::AbsWakeUpListener &listener) override;

    /** @brief Stop and join the thread */
    void stop() override;

    /**
     * @brief Get the last simulated time given by Gazebo
     * @return The simulated time; zero before the first one
     */
    [[nodiscard]] time::Duration now() const override;

    void wakeUpAt(std::optional<time::Duration> deadline) override;
    void lock() override;
    void unlock() override;

    /**
     * @brief Give the simulated time of Gazebo
     * @note A time earlier than the current one is ignored: the clock never goes back.
     * @param simulatedTime The simulated time, since the start of the simulation
     */
    void onSimulatedTime(time::Duration simulatedTime);

    /**
     * @brief Wait, in real time, for the first simulated time given by Gazebo
     * @param timeout How long to wait, in real time
     * @return True once a time is known, false if none came in time
     */
    [[nodiscard]] bool waitForFirstTime(std::chrono::milliseconds timeout);

  private:
    /** @brief The loop of the thread: waits for the deadline, then wakes up the listener */
    void run(time::AbsWakeUpListener &listener);

  private:
    std::atomic<time::Duration::rep> m_now{0};
    std::mutex m_mutex;
    std::condition_variable m_wakeUp;
    std::condition_variable m_firstTime;
    bool m_hasTime{false};
    std::optional<time::Duration> m_deadline;
    bool m_stopping{false};
    std::thread m_thread;
};

} // namespace quadrille::sim
