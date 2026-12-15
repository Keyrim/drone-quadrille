#include "imu/stm32f405/freertos_imu_driver.hpp"

#include "imu/services/abs_imu_driver_listener.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <cstdint>

namespace quadrille::imu
{

namespace
{

    /** @brief The priority of the task: the one of the receive tasks of the links, below the
     *         tasks of the clocks */
    constexpr UBaseType_t TASK_PRIORITY = configMAX_PRIORITIES - 2U;

} // namespace

FreeRtosImuDriver::StartResult FreeRtosImuDriver::start(AbsImuDriverListener &listener)
{
    if (m_task.load() != nullptr)
    {
        return StartResult::OK; // called once: the task runs already
    }
    m_listener = &listener; // before the task, which reads it
    TaskHandle_t task = xTaskCreateStatic(&FreeRtosImuDriver::TaskEntry,
                                          "imu",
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

void FreeRtosImuDriver::wakeUp()
{
    TaskHandle_t task = m_task.load();
    if (task != nullptr)
    {
        xTaskNotifyGive(task);
    }
}

void FreeRtosImuDriver::wakeUpFromInterrupt()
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

std::uint32_t FreeRtosImuDriver::minimumFreeStackWords() const
{
    TaskHandle_t task = m_task.load();
    if (task == nullptr)
    {
        return 0;
    }
    return static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(task));
}

void FreeRtosImuDriver::TaskEntry(void *driver)
{
    static_cast<FreeRtosImuDriver *>(driver)->run();
}

void FreeRtosImuDriver::run()
{
    for (;;)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        m_listener->onWakeUp();
    }
}

} // namespace quadrille::imu
