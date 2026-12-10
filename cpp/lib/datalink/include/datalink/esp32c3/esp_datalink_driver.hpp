#pragma once

#include "datalink/services/abs_datalink_driver.hpp"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace quadrille::datalink
{

class AbsDatalinkDriverListener;

/**
 * @brief The driver of datalink on the Wi-Fi module: a task of the FreeRTOS of ESP-IDF woken up
 *        by a task notification, and a mutex
 * @note Never destroyed. Started by a task, as the scheduler of ESP-IDF runs before app_main():
 *       its task is published to the other tasks once made. Its task has the priority below the
 *       receive tasks of the links and the tasks of the clocks: the work of datalink never delays
 *       them.
 */
class EspDatalinkDriver : public AbsDatalinkDriver
{
  public:
    /** @brief The depth of the stack of the task, in bytes, as ESP-IDF counts it: more than a
     *         quarter left free, as the check of the module measures, when a context switch
     *         saves its registers at the deepest call */
    static constexpr std::size_t STACK_DEPTH = 3584;

  public:
    /** @brief Constructor; nothing runs, the mutexes are made */
    EspDatalinkDriver();

    /** @brief Never destroyed: lives as long as the program */
    ~EspDatalinkDriver() override = default;

    EspDatalinkDriver(const EspDatalinkDriver &) = delete;
    EspDatalinkDriver(EspDatalinkDriver &&) = delete;
    EspDatalinkDriver &operator=(const EspDatalinkDriver &) = delete;
    EspDatalinkDriver &operator=(EspDatalinkDriver &&) = delete;

  public:
    /**
     * @brief Make the task, if not yet, and ask a first call of the listener
     * @note The task is never deleted: started again after stop(), the driver gives it the new
     *       listener.
     */
    [[nodiscard]] StartResult start(AbsDatalinkDriverListener &listener) override;

    /** @brief Stop calling the listener, once the call in progress, if any, is over */
    void stop() override;

    /** @brief Notify the task; the notifications that come before a call make one call */
    void wakeUp() override;

    void lock() override;
    void unlock() override;

    /**
     * @brief Get the least stack the task has ever left free
     * @return The bytes, 0 when the task is not made
     */
    [[nodiscard]] std::uint32_t minimumFreeStackBytes() const;

  private:
    /**
     * @brief The entry of the task, given the driver
     * @param driver The driver, as the task creation gives it
     */
    static void TaskEntry(void *driver);

    /** @brief The loop of the task: waits for a notification, then calls the listener */
    [[noreturn]] void run();

  private:
    AbsDatalinkDriverListener *m_listener{nullptr}; ///< Guarded by m_callMutex
    StaticSemaphore_t m_lockBuffer{};
    SemaphoreHandle_t m_lock{nullptr}; ///< The lock of datalink, taken by lock()
    StaticSemaphore_t m_callMutexBuffer{};
    SemaphoreHandle_t m_callMutex{nullptr}; ///< Held by the task during a call of the listener
    std::array<StackType_t, STACK_DEPTH> m_stack{};
    StaticTask_t m_taskBuffer{};
    std::atomic<TaskHandle_t> m_task{nullptr}; ///< Written once by start(), read by any task
};

} // namespace quadrille::datalink
