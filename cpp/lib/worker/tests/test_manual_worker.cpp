#include "manual_worker.hpp"

#include "worker/services/abs_worker.hpp"
#include "worker/services/abs_worker_listener.hpp"

#include <gtest/gtest.h>

namespace quadrille::worker
{

namespace
{

    /** @brief A listener that counts its calls, and wakes the worker in its first one if asked */
    class CountingListener final : public AbsWorkerListener
    {
      public:
        explicit CountingListener(AbsWorker &worker)
            : m_worker(worker)
        {
        }

        void onWakeUp() override
        {
            ++calls;
            if (wakesInFirstCall && calls == 1)
            {
                m_worker.wakeUp();
            }
        }

        int calls{0};
        bool wakesInFirstCall{false};

      private:
        AbsWorker &m_worker;
    };

} // namespace

TEST(ManualWorkerTest, RunPendingCallsOnceForSeveralWakeUps)
{
    ManualWorker worker;
    CountingListener listener(worker);
    ASSERT_EQ(worker.start(listener), AbsWorker::StartResult::OK);

    worker.wakeUp();
    worker.wakeUp();
    worker.wakeUpFromInterrupt();
    worker.runPending();

    EXPECT_EQ(listener.calls, 1);
}

TEST(ManualWorkerTest, AWakeUpDuringACallMakesOneMore)
{
    ManualWorker worker;
    CountingListener listener(worker);
    listener.wakesInFirstCall = true;
    ASSERT_EQ(worker.start(listener), AbsWorker::StartResult::OK);

    worker.wakeUp();
    worker.runPending();

    EXPECT_EQ(listener.calls, 2);
}

TEST(ManualWorkerTest, NothingRunsBeforeStart)
{
    ManualWorker worker;
    const CountingListener listener(worker);

    worker.wakeUp();
    worker.runPending();

    EXPECT_EQ(listener.calls, 0);
}

} // namespace quadrille::worker
