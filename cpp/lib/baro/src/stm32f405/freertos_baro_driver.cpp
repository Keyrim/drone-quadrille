#include "baro/stm32f405/freertos_baro_driver.hpp"

#include "baro/services/abs_baro_driver_listener.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <cstdint>

namespace quadrille::baro
{

namespace
{

    /** @brief The priority of the task: just below the one of the task of imu */
    constexpr UBaseType_t TASK_PRIORITY = configMAX_PRIORITIES - 3U;

} // namespace

FreeRtosBaroDriver::StartResult FreeRtosBaroDriver::start(AbsBaroDriverListener &listener)
{
    if (m_task.load() != nullptr)
    {
        return StartResult::OK; // called once: the task runs already
    }
    m_listener = &listener; // before the task, which reads it
    TaskHandle_t task = xTaskCreateStatic(&FreeRtosBaroDriver::TaskEntry,
                                          "baro",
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
    return StartResult::OK;
}

void FreeRtosBaroDriver::wakeUp()
{
    TaskHandle_t task = m_task.load();
    if (task != nullptr)
    {
        xTaskNotifyGive(task);
    }
}

void FreeRtosBaroDriver::wakeUpFromInterrupt()
{
    TaskHandle_t task = m_task.load();
    if (task == nullptr)
    {
        return;
    }
    BaseType_t higherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(task, &higherPriorityTaskWoken);
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

std::uint32_t FreeRtosBaroDriver::minimumFreeStackWords() const
{
    TaskHandle_t task = m_task.load();
    if (task == nullptr)
    {
        return 0;
    }
    return static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(task));
}

void FreeRtosBaroDriver::TaskEntry(void *driver)
{
    static_cast<FreeRtosBaroDriver *>(driver)->run();
}

void FreeRtosBaroDriver::run()
{
    for (;;)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        m_listener->onWakeUp();
    }
}

} // namespace quadrille::baro
