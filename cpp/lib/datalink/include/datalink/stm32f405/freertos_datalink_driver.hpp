#pragma once

#include "datalink/services/abs_datalink_driver.hpp"

#include <FreeRTOS.h>
#include <semphr.h>
#include <task.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace quadrille::datalink
{

class AbsDatalinkDriverListener;

/**
 * @brief The driver of datalink on the flight controller board: a FreeRTOS task woken up by a
 *        task notification, and a mutex
 * @note Made at start-up, before the scheduler of FreeRTOS starts, and never destroyed. Its task
 *       has the priority below the receive tasks of the links and the tasks of the clocks: the
 *       work of datalink never delays them.
 */
class FreeRtosDatalinkDriver : public AbsDatalinkDriver
{
  public:
    /** @brief The depth of the stack of the task, in words: 4 KB, for the about 2.5 KB the task
     *         of a relay uses at the deepest, as the check of the Wi-Fi module measures with the
     *         same scenario; the check of the board measures what is left */
    static constexpr std::size_t STACK_DEPTH = 1024;

  public:
    /** @brief Constructor; nothing runs, the mutexes are made */
    FreeRtosDatalinkDriver();

    /** @brief Never destroyed: lives as long as the program */
    ~FreeRtosDatalinkDriver() override = default;

    FreeRtosDatalinkDriver(const FreeRtosDatalinkDriver &) = delete;
    FreeRtosDatalinkDriver(FreeRtosDatalinkDriver &&) = delete;
    FreeRtosDatalinkDriver &operator=(const FreeRtosDatalinkDriver &) = delete;
    FreeRtosDatalinkDriver &operator=(FreeRtosDatalinkDriver &&) = delete;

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
     * @return The words, 0 when the task is not made
     */
    [[nodiscard]] std::uint32_t minimumFreeStackWords() const;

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
