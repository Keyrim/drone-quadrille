#include "telemetry/stm32f405/freertos_telemetry_driver.hpp"

#include "telemetry/services/abs_telemetry_driver_listener.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <semphr.h>
#include <task.h>

#include <cstdint>

namespace quadrille::telemetry
{

namespace
{

    /** @brief The priority of the task: below the tasks of the sensors (`imu` at
     *         configMAX_PRIORITIES - 2U, `baro` and `datalink` at - 3U), which its work never
     *         delays */
    constexpr UBaseType_t TASK_PRIORITY = configMAX_PRIORITIES - 4U;

} // namespace

FreeRtosTelemetryDriver::FreeRtosTelemetryDriver()
    : m_lock(xSemaphoreCreateMutexStatic(&m_lockBuffer)),
      m_callMutex(xSemaphoreCreateMutexStatic(&m_callMutexBuffer))
{
}

FreeRtosTelemetryDriver::StartResult FreeRtosTelemetryDriver::start(
    AbsTelemetryDriverListener &listener)
{
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = &listener;
    xSemaphoreGive(m_callMutex);
    if (m_task.load() == nullptr)
    {
        // A link started before may call wakeUp() meanwhile: it reads m_task.
        TaskHandle_t task = xTaskCreateStatic(&FreeRtosTelemetryDriver::TaskEntry,
                                              "telemetry",
                                              STACK_DEPTH,
                                              this,
                                              TASK_PRIORITY,
                                              m_stack.data(),
                                              &m_taskBuffer);
        if (task == nullptr)
        {
            return StartResult::NO_CONTEXT;
        }
        m_task.store(task);
    }
    // A first call: what was asked before the start is not lost.
    xTaskNotifyGive(m_task.load());
    return StartResult::OK;
}

void FreeRtosTelemetryDriver::stop()
{
    // Waits for a call of the listener in progress: the task holds the mutex during it.
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = nullptr;
    xSemaphoreGive(m_callMutex);
}

void FreeRtosTelemetryDriver::wakeUp()
{
    TaskHandle_t task = m_task.load();
    if (task != nullptr)
    {
        xTaskNotifyGive(task);
    }
}

void FreeRtosTelemetryDriver::lock()
{
    xSemaphoreTake(m_lock, portMAX_DELAY);
}

void FreeRtosTelemetryDriver::unlock()
{
    xSemaphoreGive(m_lock);
}

std::uint32_t FreeRtosTelemetryDriver::minimumFreeStackWords() const
{
    TaskHandle_t task = m_task.load();
    if (task == nullptr)
    {
        return 0;
    }
    return static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(task));
}

void FreeRtosTelemetryDriver::TaskEntry(void *driver)
{
    static_cast<FreeRtosTelemetryDriver *>(driver)->run();
}

void FreeRtosTelemetryDriver::run()
{
    for (;;)
    {
        // Notifications that came before this one make this one call; one during the call stays
        // pending and makes the next.
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        xSemaphoreTake(m_callMutex, portMAX_DELAY);
        if (m_listener != nullptr)
        {
            m_listener->onWakeUp();
        }
        xSemaphoreGive(m_callMutex);
    }
}

} // namespace quadrille::telemetry
