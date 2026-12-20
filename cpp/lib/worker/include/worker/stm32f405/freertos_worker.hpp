#pragma once

#include "worker/services/abs_worker.hpp"

#include <FreeRTOS.h>
#include <task.h>

#include <atomic>
#include <cstdint>
#include <span>

namespace quadrille::worker
{

class AbsWorkerListener;

/**
 * @brief The worker on the flight controller board: a FreeRTOS task woken up by a task
 *        notification
 * @note Made at start-up and never destroyed.
 */
class FreeRtosWorker final : public AbsWorker
{
  public:
    /**
     * @brief Constructor; the task is made by start()
     * @param name The name of the task; must outlive the worker
     * @param priority The priority of the task
     * @param stack The stack of the task, held by the owner; must outlive the worker
     */
    FreeRtosWorker(const char *name, UBaseType_t priority, std::span<StackType_t> stack);

    /** @brief Never destroyed: lives as long as the program */
    ~FreeRtosWorker() override = default;

    FreeRtosWorker(const FreeRtosWorker &) = delete;
    FreeRtosWorker(FreeRtosWorker &&) = delete;
    FreeRtosWorker &operator=(const FreeRtosWorker &) = delete;
    FreeRtosWorker &operator=(FreeRtosWorker &&) = delete;

  public:
    /** @copydoc AbsWorker::start
     *  @note Before the scheduler of FreeRTOS starts, or from a task. */
    [[nodiscard]] StartResult start(AbsWorkerListener &listener) override;

    /** @brief Notify the task */
    void wakeUp() override;

    /** @brief Notify the task from an interrupt, and switch to it if it is the most urgent */
    void wakeUpFromInterrupt() override;

    /**
     * @brief Get the least stack the task has ever left free
     * @return The words, 0 when the task is not made
     */
    [[nodiscard]] std::uint32_t minimumFreeStackWords() const;

  private:
    /**
     * @brief The entry of the task, given the worker
     * @param worker The worker, as the task creation gives it
     */
    static void TaskEntry(void *worker);

    /** @brief The loop of the task: waits for a notification, then calls the listener */
    [[noreturn]] void run();

  private:
    const char *m_name;
    UBaseType_t m_priority;
    std::span<StackType_t> m_stack;
    AbsWorkerListener *m_listener{nullptr};
    StaticTask_t m_taskBuffer{};
    std::atomic<TaskHandle_t> m_task{nullptr};
};

} // namespace quadrille::worker
