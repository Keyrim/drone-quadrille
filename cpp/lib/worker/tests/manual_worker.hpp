#pragma once

#include "worker/services/abs_worker.hpp"
#include "worker/services/abs_worker_listener.hpp"

namespace quadrille::worker
{

/**
 * @brief A worker for the tests: the task is the thread of the test, which runs the calls asked
 *        when it says
 */
class ManualWorker : public AbsWorker
{
  public:
    [[nodiscard]] StartResult start(AbsWorkerListener &listener) override
    {
        if (startResult == StartResult::OK)
        {
            m_listener = &listener;
        }
        return startResult;
    }

    void wakeUp() override
    {
        m_pending = true;
    }

    void wakeUpFromInterrupt() override
    {
        m_pending = true;
    }

    /** @brief Call the listener while a wake-up is pending: one asked during a call makes one more
     */
    void runPending()
    {
        while (m_listener != nullptr && m_pending)
        {
            m_pending = false;
            m_listener->onWakeUp();
        }
    }

    StartResult startResult{StartResult::OK}; ///< What start() returns

  private:
    AbsWorkerListener *m_listener{nullptr};
    bool m_pending{false};
};

} // namespace quadrille::worker
