#include "time/esp32c3/esp_timer_clock_driver.hpp"

#include "time/services/abs_wake_up_listener.hpp"
#include "time/types/clocks.hpp"

#include <esp_err.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <algorithm>
#include <cstdint>
#include <optional>

namespace quadrille::time
{

namespace
{

    /** @brief The priority of the tasks of the clocks: that of the task of esp_timer, which only
     *         wakes them up */
    constexpr UBaseType_t TASK_PRIORITY = configMAX_PRIORITIES - 3U;

    /** @brief The latest alarm, from now: a farther deadline wakes the task up early, and the
     *         listener gives it again */
    constexpr std::int64_t MAX_ALARM_AHEAD_US = 3'600'000'000;

} // namespace

EspTimerClockDriver::EspTimerClockDriver()
    : m_mutex(xSemaphoreCreateMutexStatic(&m_mutexBuffer)),
      m_callMutex(xSemaphoreCreateMutexStatic(&m_callMutexBuffer))
{
}

EspTimerClockDriver::StartResult EspTimerClockDriver::start(AbsWakeUpListener &listener)
{
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = &listener;
    xSemaphoreGive(m_callMutex);
    if (m_task != nullptr)
    {
        wakeUpTask(); // started again after stop(): the listener gives its deadline
        return StartResult::OK;
    }

    const esp_timer_create_args_t timerArgs{
        .callback = &EspTimerClockDriver::OnAlarm,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "time",
        .skip_unhandled_events = false,
    };
    if (esp_timer_create(&timerArgs, &m_timer) != ESP_OK)
    {
        return StartResult::NO_ALARM;
    }

    m_task = xTaskCreateStatic(&EspTimerClockDriver::TaskEntry,
                               "time",
                               STACK_DEPTH,
                               this,
                               TASK_PRIORITY,
                               m_stack.data(),
                               &m_taskBuffer);
    if (m_task == nullptr)
    {
        return StartResult::NO_CONTEXT;
    }
    // A first wake-up: the listener gives its first deadline, if one was armed before.
    wakeUpTask();
    return StartResult::OK;
}

void EspTimerClockDriver::stop()
{
    // Waits for a call of the listener in progress: the task holds the mutex during it.
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = nullptr;
    xSemaphoreGive(m_callMutex);
}

Duration EspTimerClockDriver::now() const
{
    return Duration{esp_timer_get_time()};
}

void EspTimerClockDriver::wakeUpAt(std::optional<Duration> deadline)
{
    if (m_timer == nullptr)
    {
        return; // not started: start() wakes up the task once
    }
    // Stopped first, as esp_timer requires; a timer not running only returns an error.
    static_cast<void>(esp_timer_stop(m_timer));
    if (!deadline.has_value())
    {
        return;
    }
    // esp_timer refuses a deadline too far in the past: the task is then woken up now.
    const std::int64_t latest = esp_timer_get_time() + MAX_ALARM_AHEAD_US;
    const std::int64_t alarm = std::min(deadline->count(), latest);
    if (alarm < 0 || esp_timer_start_once_at(m_timer, static_cast<std::uint64_t>(alarm)) != ESP_OK)
    {
        wakeUpTask();
    }
}

void EspTimerClockDriver::lock()
{
    xSemaphoreTake(m_mutex, portMAX_DELAY);
}

void EspTimerClockDriver::unlock()
{
    xSemaphoreGive(m_mutex);
}

void EspTimerClockDriver::OnAlarm(void *driver)
{
    static_cast<EspTimerClockDriver *>(driver)->wakeUpTask();
}

void EspTimerClockDriver::TaskEntry(void *driver)
{
    static_cast<EspTimerClockDriver *>(driver)->run();
}

void EspTimerClockDriver::wakeUpTask()
{
    if (m_task != nullptr)
    {
        xTaskNotifyGive(m_task);
    }
}

void EspTimerClockDriver::run()
{
    for (;;)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        xSemaphoreTake(m_callMutex, portMAX_DELAY);
        if (m_listener != nullptr)
        {
            m_listener->onWakeUp();
        }
        xSemaphoreGive(m_callMutex);
    }
}

} // namespace quadrille::time
