#include "time/esp32c3/esp_timer_clock_driver.hpp"

#include "time/services/abs_wake_up_listener.hpp"
#include "time/types/clocks.hpp"

#include <esp_err.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <cstdint>
#include <optional>

namespace quadrille::time
{

namespace
{

    /** @brief The priority of the tasks of the clocks: that of the task of esp_timer, which only
     *         wakes them up */
    constexpr UBaseType_t TASK_PRIORITY = configMAX_PRIORITIES - 3U;

} // namespace

EspTimerClockDriver::EspTimerClockDriver()
    : m_mutex(xSemaphoreCreateMutexStatic(&m_mutexBuffer))
{
}

bool EspTimerClockDriver::start(AbsWakeUpListener &listener)
{
    if (m_task != nullptr)
    {
        return true;
    }
    m_listener = &listener;

    const esp_timer_create_args_t timerArgs{
        .callback = &EspTimerClockDriver::OnAlarm,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "time",
        .skip_unhandled_events = false,
    };
    if (esp_timer_create(&timerArgs, &m_timer) != ESP_OK)
    {
        return false;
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
        return false;
    }
    // A first wake-up: the listener gives its first deadline, if one was armed before.
    wakeUpTask();
    return true;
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
    // A deadline already past is refused by esp_timer: the task is woken up now.
    const auto alarm = static_cast<std::uint64_t>(deadline->count());
    if (deadline->count() < 0 || esp_timer_start_once_at(m_timer, alarm) != ESP_OK)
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
        m_listener->onWakeUp();
    }
}

} // namespace quadrille::time
