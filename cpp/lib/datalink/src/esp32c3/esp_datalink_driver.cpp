#include "datalink/esp32c3/esp_datalink_driver.hpp"

#include "datalink/services/abs_datalink_driver_listener.hpp"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <cstdint>

namespace quadrille::datalink
{

namespace
{

    /** @brief The priority of the task: below the receive task of the UART link, which must never
     *         be late behind its work, and below the tasks of the clocks, which have the priority
     *         of the task of esp_timer */
    constexpr UBaseType_t TASK_PRIORITY = configMAX_PRIORITIES - 5U;

} // namespace

EspDatalinkDriver::EspDatalinkDriver()
    : m_lock(xSemaphoreCreateMutexStatic(&m_lockBuffer)),
      m_callMutex(xSemaphoreCreateMutexStatic(&m_callMutexBuffer))
{
}

EspDatalinkDriver::StartResult EspDatalinkDriver::start(AbsDatalinkDriverListener &listener)
{
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = &listener;
    xSemaphoreGive(m_callMutex);
    if (m_task.load() == nullptr)
    {
        const TaskHandle_t task = xTaskCreateStatic(&EspDatalinkDriver::TaskEntry,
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

void EspDatalinkDriver::stop()
{
    // Waits for a call of the listener in progress: the task holds the mutex during it.
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = nullptr;
    xSemaphoreGive(m_callMutex);
}

void EspDatalinkDriver::wakeUp()
{
    const TaskHandle_t task = m_task.load();
    if (task != nullptr)
    {
        xTaskNotifyGive(task);
    }
}

void EspDatalinkDriver::lock()
{
    xSemaphoreTake(m_lock, portMAX_DELAY);
}

void EspDatalinkDriver::unlock()
{
    xSemaphoreGive(m_lock);
}

std::uint32_t EspDatalinkDriver::minimumFreeStackBytes() const
{
    const TaskHandle_t task = m_task.load();
    if (task == nullptr)
    {
        return 0;
    }
    return static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(task));
}

void EspDatalinkDriver::TaskEntry(void *driver)
{
    static_cast<EspDatalinkDriver *>(driver)->run();
}

void EspDatalinkDriver::run()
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
