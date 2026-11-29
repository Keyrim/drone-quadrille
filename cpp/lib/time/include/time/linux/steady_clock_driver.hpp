#pragma once

#include "time/services/abs_clock_driver.hpp"
#include "time/types/clocks.hpp"

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <thread>

namespace quadrille::time
{

/**
 * @brief A clock driver on Linux, in real time: the steady clock of the OS, and a thread that
 *        makes the calls at their deadlines
 * @note Drives the system clock on the laptop, and the logical clock of the programs of the
 *       laptop that are not simulated.
 */
class SteadyClockDriver : public AbsClockDriver
{
  public:
    /** @brief Constructor; the clock is at zero now */
    SteadyClockDriver();

    /**
     * @brief Destructor; stops and joins the thread
     * @note Never called from a call made by the thread.
     */
    ~SteadyClockDriver() override;

    SteadyClockDriver(const SteadyClockDriver &) = delete;
    SteadyClockDriver(SteadyClockDriver &&) = delete;
    SteadyClockDriver &operator=(const SteadyClockDriver &) = delete;
    SteadyClockDriver &operator=(SteadyClockDriver &&) = delete;

  public:
    [[nodiscard]] bool start(AbsWakeUpListener &listener) override;
    [[nodiscard]] Duration now() const override;
    void wakeUpAt(std::optional<Duration> deadline) override;
    void lock() override;
    void unlock() override;

    /**
     * @brief Get the display offset given by the OS: its time of Unix when this clock was at
     *        zero
     * @return The display offset
     */
    [[nodiscard]] Duration displayOffsetFromOs() const;

  private:
    /** @brief The loop of the thread: waits for the deadline, then wakes up the listener */
    void run(AbsWakeUpListener &listener);

  private:
    const std::chrono::steady_clock::time_point m_start;
    std::mutex m_mutex;
    std::condition_variable m_wakeUp;
    std::optional<Duration> m_deadline;
    bool m_stopping{false};
    std::thread m_thread;
};

} // namespace quadrille::time
