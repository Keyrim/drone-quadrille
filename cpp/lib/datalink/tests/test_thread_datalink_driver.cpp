#include "datalink/linux/thread_datalink_driver.hpp"

#include "datalink/services/abs_datalink_driver.hpp"
#include "datalink/services/abs_datalink_driver_listener.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace quadrille::datalink
{
namespace
{

    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""s;

    constexpr int WAKE_UPS = 100;

    /** @brief Counts its calls, and blocks inside each until the test lets it out */
    class GatedListener final : public AbsDatalinkDriverListener
    {
      public:
        void onWakeUp() override
        {
            std::unique_lock guard{m_mutex};
            ++m_entered;
            m_changed.notify_all();
            m_changed.wait(guard, [this] { return m_open; });
            ++m_finished;
            m_changed.notify_all();
        }

        /** @brief Let the calls out, the one in progress and the next ones */
        void open()
        {
            const std::scoped_lock guard{m_mutex};
            m_open = true;
            m_changed.notify_all();
        }

        /** @brief Wait until the listener was called count times; @return false after 2 s */
        bool waitEntered(int count)
        {
            std::unique_lock guard{m_mutex};
            return m_changed.wait_for(guard, 2s, [&] { return m_entered >= count; });
        }

        /** @brief Wait until count calls returned; @return false after 2 s */
        bool waitFinished(int count)
        {
            std::unique_lock guard{m_mutex};
            return m_changed.wait_for(guard, 2s, [&] { return m_finished >= count; });
        }

        int finished()
        {
            const std::scoped_lock guard{m_mutex};
            return m_finished;
        }

      private:
        std::mutex m_mutex;
        std::condition_variable m_changed;
        int m_entered{0};
        int m_finished{0};
        bool m_open{false};
    };

    TEST(ThreadDatalinkDriver, CallsTheListenerAfterAWakeUp)
    {
        ThreadDatalinkDriver driver;
        GatedListener listener;
        listener.open();
        ASSERT_EQ(driver.start(listener), AbsDatalinkDriver::StartResult::OK);

        driver.wakeUp();

        EXPECT_TRUE(listener.waitFinished(1));
        driver.stop();
    }

    TEST(ThreadDatalinkDriver, ManyWakeUpsDuringACallMakeOneMoreCall)
    {
        ThreadDatalinkDriver driver;
        GatedListener listener;
        ASSERT_EQ(driver.start(listener), AbsDatalinkDriver::StartResult::OK);
        driver.wakeUp();
        ASSERT_TRUE(listener.waitEntered(1)); // The call is in progress, blocked.

        for (int count = 0; count < WAKE_UPS; ++count)
        {
            driver.wakeUp();
        }
        listener.open();

        EXPECT_TRUE(listener.waitFinished(2));
        driver.stop();
        EXPECT_EQ(listener.finished(), 2);
    }

    TEST(ThreadDatalinkDriver, StopWaitsForTheCallInProgress)
    {
        ThreadDatalinkDriver driver;
        GatedListener listener;
        ASSERT_EQ(driver.start(listener), AbsDatalinkDriver::StartResult::OK);
        driver.wakeUp();
        ASSERT_TRUE(listener.waitEntered(1));

        std::atomic<bool> stopped{false};
        std::thread stopper{[&] {
            driver.stop();
            stopped.store(true);
        }};
        std::this_thread::sleep_for(100ms);
        EXPECT_FALSE(stopped.load()); // The call has not returned: stop() waits.

        listener.open();
        stopper.join();
        EXPECT_TRUE(stopped.load());
        EXPECT_EQ(listener.finished(), 1);
    }

    TEST(ThreadDatalinkDriver, WakeUpsAfterStopCallNothing)
    {
        ThreadDatalinkDriver driver;
        GatedListener listener;
        listener.open();
        ASSERT_EQ(driver.start(listener), AbsDatalinkDriver::StartResult::OK);
        driver.stop();

        driver.wakeUp();
        std::this_thread::sleep_for(50ms);

        EXPECT_EQ(listener.finished(), 0);
    }

    TEST(ThreadDatalinkDriver, TheLockIsHeldByOneThreadAtATime)
    {
        ThreadDatalinkDriver driver;
        driver.lock();
        std::atomic<bool> taken{false};
        std::thread other{[&] {
            driver.lock();
            taken.store(true);
            driver.unlock();
        }};
        std::this_thread::sleep_for(50ms);
        EXPECT_FALSE(taken.load());

        // A wake-up with the lock held does not wait for it.
        driver.wakeUp();
        driver.unlock();
        other.join();
        EXPECT_TRUE(taken.load());
    }

} // namespace
} // namespace quadrille::datalink
