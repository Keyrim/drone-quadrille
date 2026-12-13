#include "datalink/stm32f405/freertos_datalink_driver.hpp"

#include "datalink/services/abs_datalink_driver_listener.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <semphr.h>
#include <task.h>

#include <cstdint>

namespace quadrille::datalink
{

namespace
{

    /** @brief The priority of the task: below the receive tasks of the links, which must never be
     *         late behind its work, and below the tasks of the clocks */
    constexpr UBaseType_t TASK_PRIORITY = configMAX_PRIORITIES - 3U;

} // namespace

FreeRtosDatalinkDriver::FreeRtosDatalinkDriver()
    : m_lock(xSemaphoreCreateMutexStatic(&m_lockBuffer)),
      m_callMutex(xSemaphoreCreateMutexStatic(&m_callMutexBuffer))
{
}

FreeRtosDatalinkDriver::StartResult FreeRtosDatalinkDriver::start(
    AbsDatalinkDriverListener &listener)
{
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = &listener;
    xSemaphoreGive(m_callMutex);
    if (m_task.load() == nullptr)
    {
        // A link started before may call wakeUp() meanwhile: it reads m_task.
        TaskHandle_t task = xTaskCreateStatic(&FreeRtosDatalinkDriver::TaskEntry,
                                              "datalink",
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

void FreeRtosDatalinkDriver::stop()
{
    // Waits for a call of the listener in progress: the task holds the mutex during it.
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = nullptr;
    xSemaphoreGive(m_callMutex);
}

void FreeRtosDatalinkDriver::wakeUp()
{
    TaskHandle_t task = m_task.load();
    if (task != nullptr)
    {
        xTaskNotifyGive(task);
    }
}

void FreeRtosDatalinkDriver::lock()
{
    xSemaphoreTake(m_lock, portMAX_DELAY);
}

void FreeRtosDatalinkDriver::unlock()
{
    xSemaphoreGive(m_lock);
}

std::uint32_t FreeRtosDatalinkDriver::minimumFreeStackWords() const
{
    TaskHandle_t task = m_task.load();
    if (task == nullptr)
    {
        return 0;
    }
    return static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(task));
}

void FreeRtosDatalinkDriver::TaskEntry(void *driver)
{
    static_cast<FreeRtosDatalinkDriver *>(driver)->run();
}

void FreeRtosDatalinkDriver::run()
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

} // namespace quadrille::datalink
