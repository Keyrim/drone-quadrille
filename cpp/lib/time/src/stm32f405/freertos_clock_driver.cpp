#include "time/stm32f405/freertos_clock_driver.hpp"

#include "time/services/abs_wake_up_listener.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/types/clocks.hpp"

#include <FreeRTOS.h>
#include <portmacro.h>
#include <projdefs.h>
#include <semphr.h>
#include <task.h>

#include <cstdint>
#include <optional>

namespace quadrille::time
{

namespace
{

    /** @brief The priority of the tasks of the clocks: the highest */
    constexpr UBaseType_t TASK_PRIORITY = configMAX_PRIORITIES - 1U;

} // namespace

FreeRtosClockDriver::FreeRtosClockDriver(Tim5Counter &counter, Tim5Counter::Channel channel)
    : m_counter(counter),
      m_channel(channel),
      m_mutex(xSemaphoreCreateMutexStatic(&m_mutexBuffer)),
      m_callMutex(xSemaphoreCreateMutexStatic(&m_callMutexBuffer))
{
}

FreeRtosClockDriver::StartResult FreeRtosClockDriver::start(AbsWakeUpListener &listener)
{
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = &listener;
    xSemaphoreGive(m_callMutex);
    if (m_task != nullptr)
    {
        xTaskNotifyGive(m_task); // started again after stop(): the listener gives its deadline
        return StartResult::OK;
    }
    m_counter.start();
    m_task = xTaskCreateStatic(&FreeRtosClockDriver::TaskEntry,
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
    m_counter.attach(m_channel, *this);
    // A first wake-up: the listener gives its first deadline, if one was armed before.
    xTaskNotifyGive(m_task);
    return StartResult::OK;
}

void FreeRtosClockDriver::stop()
{
    // Waits for a call of the listener in progress: the task holds the mutex during it.
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = nullptr;
    xSemaphoreGive(m_callMutex);
}

Duration FreeRtosClockDriver::now() const
{
    return m_counter.now();
}

void FreeRtosClockDriver::wakeUpAt(std::optional<Duration> deadline)
{
    if (!deadline.has_value())
    {
        return; // the channel still matches once per turn of the counter: an allowed wake-up
    }
    // The channel compares the low 32 bits: a deadline more than 71 minutes ahead matches early,
    // and the listener, finding nothing to do, gives it again.
    m_counter.armCompare(m_channel, static_cast<std::uint32_t>(deadline->count()));
    // A deadline already past when armed never matches: the task is woken up now.
    if (m_task != nullptr && m_counter.now() >= *deadline)
    {
        xTaskNotifyGive(m_task);
    }
}

void FreeRtosClockDriver::lock()
{
    xSemaphoreTake(m_mutex, portMAX_DELAY);
}

void FreeRtosClockDriver::unlock()
{
    xSemaphoreGive(m_mutex);
}

void FreeRtosClockDriver::onCompare()
{
    if (m_task == nullptr)
    {
        return;
    }
    BaseType_t higherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(m_task, &higherPriorityTaskWoken);
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

void FreeRtosClockDriver::TaskEntry(void *driver)
{
    static_cast<FreeRtosClockDriver *>(driver)->run();
}

void FreeRtosClockDriver::run()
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
