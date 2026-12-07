#pragma once

#include "datalink/services/abs_datalink_driver.hpp"

#include <condition_variable>
#include <mutex>
#include <thread>

namespace quadrille::datalink
{

class AbsDatalinkDriverListener;

/** @brief The driver of datalink on the laptop: a thread of the OS, and a mutex */
class ThreadDatalinkDriver : public AbsDatalinkDriver
{
  public:
    /** @brief Constructor; nothing runs */
    ThreadDatalinkDriver() = default;

    /**
     * @brief Destructor; stops the thread
     * @note Never called from a call made by the thread.
     */
    ~ThreadDatalinkDriver() override;

    ThreadDatalinkDriver(const ThreadDatalinkDriver &) = delete;
    ThreadDatalinkDriver(ThreadDatalinkDriver &&) = delete;
    ThreadDatalinkDriver &operator=(const ThreadDatalinkDriver &) = delete;
    ThreadDatalinkDriver &operator=(ThreadDatalinkDriver &&) = delete;

  public:
    [[nodiscard]] StartResult start(AbsDatalinkDriverListener &listener) override;

    /** @brief Stop the thread, once the call in progress returns, and join it */
    void stop() override;

    void wakeUp() override;
    void lock() override;
    void unlock() override;

  private:
    /** @brief The loop of the thread: waits for a wake-up, then calls the listener */
    void run(AbsDatalinkDriverListener &listener);

  private:
    std::mutex m_lock;  ///< The lock of datalink, taken by lock()
    std::mutex m_mutex; ///< Guards the two flags; never held while the lock or the listener is
    std::condition_variable m_wakeUp;
    bool m_pending{false};  ///< A call of the listener is asked
    bool m_stopping{false}; ///< The thread must end
    std::thread m_thread;
};

} // namespace quadrille::datalink
