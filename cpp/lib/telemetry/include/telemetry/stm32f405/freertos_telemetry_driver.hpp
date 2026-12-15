#pragma once

#include "telemetry/services/abs_telemetry_driver.hpp"

#include <FreeRTOS.h>
#include <semphr.h>
#include <task.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace quadrille::telemetry
{

class AbsTelemetryDriverListener;

/**
 * @brief The driver of telemetry on the flight controller board: a FreeRTOS task woken up by a
 *        task notification, and a mutex with priority inheritance
 * @note Made at start-up, before the scheduler of FreeRTOS starts, and never destroyed. Its task
 *       has the priority below the tasks of the sensors and of datalink: the work of telemetry
 *       never delays them. The mutex is taken by the tasks that publish, by the task of
 *       telemetry and by the tasks that take a part of a configuration, never from an interrupt.
 */
class FreeRtosTelemetryDriver final : public AbsTelemetryDriver
{
  public:
    /** @brief The depth of the stack of the task, in words; the check of the board measures
     *         what is left */
    static constexpr std::size_t STACK_DEPTH = 512;

  public:
    /** @brief Constructor; nothing runs, the mutexes are made */
    FreeRtosTelemetryDriver();

    /** @brief Never destroyed: lives as long as the program */
    ~FreeRtosTelemetryDriver() override = default;

    FreeRtosTelemetryDriver(const FreeRtosTelemetryDriver &) = delete;
    FreeRtosTelemetryDriver(FreeRtosTelemetryDriver &&) = delete;
    FreeRtosTelemetryDriver &operator=(const FreeRtosTelemetryDriver &) = delete;
    FreeRtosTelemetryDriver &operator=(FreeRtosTelemetryDriver &&) = delete;

  public:
    /**
     * @brief Make the task, if not yet, and ask a first call of the listener
     * @note The task is never deleted: started again after stop(), the driver gives it the new
     *       listener.
     */
    [[nodiscard]] StartResult start(AbsTelemetryDriverListener &listener) override;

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
    AbsTelemetryDriverListener *m_listener{nullptr}; ///< Guarded by m_callMutex
    StaticSemaphore_t m_lockBuffer{};
    SemaphoreHandle_t m_lock{nullptr}; ///< The lock of telemetry, taken by lock()
    StaticSemaphore_t m_callMutexBuffer{};
    SemaphoreHandle_t m_callMutex{nullptr}; ///< Held by the task during a call of the listener
    std::array<StackType_t, STACK_DEPTH> m_stack{};
    StaticTask_t m_taskBuffer{};
    std::atomic<TaskHandle_t> m_task{nullptr}; ///< Written once by start(), read by any task
};

} // namespace quadrille::telemetry
