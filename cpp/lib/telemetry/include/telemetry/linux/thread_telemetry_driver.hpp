#pragma once

#include "telemetry/services/abs_telemetry_driver.hpp"

#include <condition_variable>
#include <mutex>
#include <thread>

namespace quadrille::telemetry
{

class AbsTelemetryDriverListener;

/** @brief The driver of telemetry on the laptop: a thread of the OS, and a mutex */
class ThreadTelemetryDriver final : public AbsTelemetryDriver
{
  public:
    /** @brief Constructor; nothing runs */
    ThreadTelemetryDriver() = default;

    /**
     * @brief Destructor; stops the thread
     * @note Never called from a call made by the thread.
     */
    ~ThreadTelemetryDriver() override;

    ThreadTelemetryDriver(const ThreadTelemetryDriver &) = delete;
    ThreadTelemetryDriver(ThreadTelemetryDriver &&) = delete;
    ThreadTelemetryDriver &operator=(const ThreadTelemetryDriver &) = delete;
    ThreadTelemetryDriver &operator=(ThreadTelemetryDriver &&) = delete;

  public:
    [[nodiscard]] StartResult start(AbsTelemetryDriverListener &listener) override;

    /** @brief Stop the thread, once the call in progress returns, and join it */
    void stop() override;

    void wakeUp() override;
    void lock() override;
    void unlock() override;

  private:
    /** @brief The loop of the thread: waits for a wake-up, then calls the listener */
    void run(AbsTelemetryDriverListener &listener);

  private:
    std::mutex m_lock;  ///< The lock of telemetry, taken by lock()
    std::mutex m_mutex; ///< Guards the two flags; never held while the lock or the listener is
    std::condition_variable m_wakeUp;
    bool m_pending{false};  ///< A call of the listener is asked
    bool m_stopping{false}; ///< The thread must end
    std::thread m_thread;
};

} // namespace quadrille::telemetry
