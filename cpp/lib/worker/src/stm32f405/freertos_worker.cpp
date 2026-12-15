#include "worker/stm32f405/freertos_worker.hpp"

#include "worker/services/abs_worker_listener.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <cstdint>
#include <span>

namespace quadrille::worker
{

FreeRtosWorker::FreeRtosWorker(const char *name, UBaseType_t priority, std::span<StackType_t> stack)
    : m_name(name),
      m_priority(priority),
      m_stack(stack)
{
}

FreeRtosWorker::StartResult FreeRtosWorker::start(AbsWorkerListener &listener)
{
    if (m_task.load() != nullptr)
    {
        return StartResult::OK; // called once: the task runs already
    }
    m_listener = &listener; // before the task, which reads it
    TaskHandle_t task = xTaskCreateStatic(&FreeRtosWorker::TaskEntry,
                                          m_name,
                                          static_cast<std::uint32_t>(m_stack.size()),
                                          this,
                                          m_priority,
                                          m_stack.data(),
                                          &m_taskBuffer);
    if (task == nullptr)
    {
        return StartResult::NO_CONTEXT;
    }
    m_task.store(task);
    return StartResult::OK;
}

void FreeRtosWorker::wakeUp()
{
    TaskHandle_t task = m_task.load();
    if (task != nullptr)
    {
        xTaskNotifyGive(task);
    }
}

void FreeRtosWorker::wakeUpFromInterrupt()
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

std::uint32_t FreeRtosWorker::minimumFreeStackWords() const
{
    TaskHandle_t task = m_task.load();
    if (task == nullptr)
    {
        return 0;
    }
    return static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(task));
}

void FreeRtosWorker::TaskEntry(void *worker)
{
    static_cast<FreeRtosWorker *>(worker)->run();
}

void FreeRtosWorker::run()
{
    for (;;)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        m_listener->onWakeUp();
    }
}

} // namespace quadrille::worker
