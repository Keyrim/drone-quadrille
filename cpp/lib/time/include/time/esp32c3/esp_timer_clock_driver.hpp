#pragma once

#include "time/services/abs_clock_driver.hpp"
#include "time/types/clocks.hpp"

#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <array>
#include <cstddef>
#include <optional>

namespace quadrille::time
{

/**
 * @brief A clock driver on the Wi-Fi module: the time of esp_timer, 64-bit microseconds since the
 *        start of the chip, a one-shot esp_timer for the deadlines, and a FreeRTOS task that makes
 *        the calls
 */
class EspTimerClockDriver : public AbsClockDriver
{
  public:
    /** @brief The depth of the stack of the task, in bytes, as ESP-IDF counts it */
    static constexpr std::size_t STACK_DEPTH = 4096;

  public:
    /** @brief Constructor */
    EspTimerClockDriver();

    /** @brief Never destroyed: lives as long as the program */
    ~EspTimerClockDriver() override = default;

    EspTimerClockDriver(const EspTimerClockDriver &) = delete;
    EspTimerClockDriver(EspTimerClockDriver &&) = delete;
    EspTimerClockDriver &operator=(const EspTimerClockDriver &) = delete;
    EspTimerClockDriver &operator=(EspTimerClockDriver &&) = delete;

  public:
    /**
     * @brief Make the esp_timer and the task
     * @note At start-up: esp_timer allocates its timer then.
     */
    [[nodiscard]] StartResult start(AbsWakeUpListener &listener) override;

    /** @brief Stop calling the listener, once the call in progress, if any, is over */
    void stop() override;

    [[nodiscard]] Duration now() const override;
    void wakeUpAt(std::optional<Duration> deadline) override;
    void lock() override;
    void unlock() override;

  private:
    /** @brief The call of the esp_timer, in its task: wakes up the task of the driver */
    static void OnAlarm(void *driver);

    /** @brief The entry of the task, given the driver */
    static void TaskEntry(void *driver);

    /** @brief Wake up the task of the driver */
    void wakeUpTask();

    /** @brief The loop of the task: waits for a wake-up, then wakes up the listener */
    [[noreturn]] void run();

  private:
    AbsWakeUpListener *m_listener{nullptr};
    esp_timer_handle_t m_timer{nullptr};
    StaticSemaphore_t m_mutexBuffer{};
    SemaphoreHandle_t m_mutex{nullptr};
    StaticSemaphore_t m_callMutexBuffer{};
    SemaphoreHandle_t m_callMutex{nullptr};
    std::array<StackType_t, STACK_DEPTH> m_stack{};
    StaticTask_t m_taskBuffer{};
    TaskHandle_t m_task{nullptr};
};

} // namespace quadrille::time
