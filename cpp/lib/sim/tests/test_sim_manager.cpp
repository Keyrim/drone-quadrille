#include "sim/services/sim_manager.hpp"

#include <gtest/gtest.h>

#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>

#include <gz/msgs/clock.pb.h>
#include <gz/transport/Node.hh>

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace quadrille::sim
{
namespace
{

    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""s;
    using Duration = act::os::Clock::duration;

    /** @brief The topic of the clock in these tests: their own, out of the way of a running Gazebo
     */
    const std::string CLOCK_TOPIC = "/quadrille/test/clock";

    /** @brief A message of the clock of Gazebo at a simulated time */
    gz::msgs::Clock clockAt(Duration simulatedTime)
    {
        gz::msgs::Clock clock;
        const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(simulatedTime);
        clock.mutable_sim()->set_sec(seconds.count());
        clock.mutable_sim()->set_nsec(static_cast<std::int32_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(simulatedTime - seconds).count()));
        return clock;
    }

    class SimManagerTest : public ::testing::Test
    {
      protected:
        static void SetUpTestSuite()
        {
            // A partition of gz-transport of their own: the tests never hear a running Gazebo, nor
            // the tests run at the same time on the same machine.
            const std::string partition = "quadrille_test_" + std::to_string(::getpid());
            // Before any thread of gz-transport: no other thread reads the environment yet.
            // NOLINTBEGIN(concurrency-mt-unsafe,misc-include-cleaner)
            ::setenv("GZ_PARTITION", partition.c_str(), 1);
            ::setenv("GZ_IP", "127.0.0.1", 1);
            // NOLINTEND(concurrency-mt-unsafe,misc-include-cleaner)
        }

        /** @brief Publish a simulated time until the manager has it, at most for a few seconds */
        bool publishUntilReceived(gz::transport::Node::Publisher &publisher, Duration simulatedTime)
        {
            const gz::msgs::Clock clock = clockAt(simulatedTime);

            const auto end = std::chrono::steady_clock::now() + 5s;
            while (std::chrono::steady_clock::now() < end)
            {
                publisher.Publish(clock);
                if (logicalNow() == simulatedTime)
                {
                    return true;
                }
                std::this_thread::sleep_for(10ms);
            }
            return false;
        }

        /** @brief Publish a simulated time until a condition holds, at most for a few seconds */
        static bool PublishUntil(gz::transport::Node::Publisher &publisher,
                                 Duration simulatedTime,
                                 const std::function<bool()> &condition)
        {
            const gz::msgs::Clock clock = clockAt(simulatedTime);

            const auto end = std::chrono::steady_clock::now() + 2s;
            while (std::chrono::steady_clock::now() < end)
            {
                publisher.Publish(clock);
                if (condition())
                {
                    return true;
                }
                std::this_thread::sleep_for(10ms);
            }
            return condition();
        }

        /** @brief Publish a time for a while, so that a manager that would take it has taken it */
        static void PublishForAWhile(gz::transport::Node::Publisher &publisher,
                                     Duration simulatedTime)
        {
            const gz::msgs::Clock clock = clockAt(simulatedTime);
            constexpr int publications = 20;
            for (int i = 0; i < publications; ++i)
            {
                publisher.Publish(clock);
                std::this_thread::sleep_for(10ms);
            }
        }

        /** @brief Start the manager while Gazebo publishes a time, as it does when it runs */
        bool initAt(gz::transport::Node::Publisher &publisher, Duration simulatedTime)
        {
            std::atomic<bool> publishing{true};
            std::thread gazebo{[&publisher, &publishing, simulatedTime] {
                while (publishing)
                {
                    publisher.Publish(clockAt(simulatedTime));
                    std::this_thread::sleep_for(10ms);
                }
            }};
            const bool started = m_sim.init();
            publishing = false;
            gazebo.join();
            return started;
        }

        /** @brief The time of the logical timers */
        Duration logicalNow()
        {
            return std::chrono::duration_cast<Duration>(
                m_sim.logicalTimers().now().time_since_epoch());
        }

        /** @brief Record the time of a call of a timer, from the thread of the transport */
        void onTimer(act::timer::Timer::StartId /*start*/)
        {
            const std::scoped_lock guard{m_callsMutex};
            m_calls.push_back(logicalNow());
        }

        /** @brief The times of the calls so far */
        std::vector<Duration> calls()
        {
            const std::scoped_lock guard{m_callsMutex};
            return m_calls;
        }

        SimManager m_sim{{.clockTopic = CLOCK_TOPIC}};
        std::mutex m_callsMutex;
        std::vector<Duration> m_calls;
        gz::transport::Node m_gazebo;
    };

    TEST_F(SimManagerTest, InitWaitsForTheClockOfGazeboThenFollowsIt)
    {
        auto publisher = m_gazebo.Advertise<gz::msgs::Clock>(CLOCK_TOPIC);
        ASSERT_TRUE(publisher);
        // Gazebo, already running: it publishes while the manager starts.
        std::atomic<bool> publishing{true};
        std::thread gazebo{[&publisher, &publishing] {
            while (publishing)
            {
                publisher.Publish(clockAt(Duration{1500ms}));
                std::this_thread::sleep_for(10ms);
            }
        }};

        const bool started = m_sim.init();
        publishing = false;
        gazebo.join();

        ASSERT_TRUE(started);
        EXPECT_EQ(logicalNow(), Duration{1500ms});
        EXPECT_TRUE(
            publishUntilReceived(publisher, Duration{std::chrono::microseconds{2'000'001}}));
    }

    TEST_F(SimManagerTest, InitFailsWithoutTheClockOfGazebo)
    {
        constexpr std::chrono::milliseconds shortTimeout{200};
        SimManager alone{
            {.clockTopic = "/quadrille/test/no_clock", .firstClockTimeout = shortTimeout}};

        EXPECT_FALSE(alone.init());
    }

    TEST_F(SimManagerTest, TheLogicalTimersStartAtTheFirstTimeOfGazebo)
    {
        auto publisher = m_gazebo.Advertise<gz::msgs::Clock>(CLOCK_TOPIC);
        ASSERT_TRUE(publisher);

        ASSERT_TRUE(initAt(publisher, Duration{5s}));

        EXPECT_EQ(logicalNow(), Duration{5s});
    }

    TEST_F(SimManagerTest, ATimeThatMovesOnCallsEachDeadlineInTheWay)
    {
        auto publisher = m_gazebo.Advertise<gz::msgs::Clock>(CLOCK_TOPIC);
        ASSERT_TRUE(publisher);
        ASSERT_TRUE(initAt(publisher, Duration{0ms}));
        // Made once the manager is: a timer is destroyed before its manager.
        act::timer::Timer timer{m_sim.logicalTimers(),
                                [this](act::timer::Timer::StartId start) { onTimer(start); }};
        timer.startPeriodic(10ms);

        ASSERT_TRUE(PublishUntil(publisher, Duration{35ms}, [this] {
            return logicalNow() == Duration{35ms};
        }));

        EXPECT_EQ(calls(), (std::vector<Duration>{Duration{10ms}, Duration{20ms}, Duration{30ms}}));
    }

    TEST_F(SimManagerTest, ATimeThatGoesBackCallsNothing)
    {
        auto publisher = m_gazebo.Advertise<gz::msgs::Clock>(CLOCK_TOPIC);
        ASSERT_TRUE(publisher);
        ASSERT_TRUE(initAt(publisher, Duration{100ms}));
        act::timer::Timer timer{m_sim.logicalTimers(),
                                [this](act::timer::Timer::StartId start) { onTimer(start); }};
        timer.startOnce(10ms);

        PublishForAWhile(publisher, Duration{50ms});

        EXPECT_EQ(logicalNow(), Duration{100ms});
        EXPECT_TRUE(calls().empty());

        // On the call itself: the time reaches 110 ms just before the call at 110 ms is made.
        ASSERT_TRUE(
            PublishUntil(publisher, Duration{110ms}, [this] { return calls().size() == 1; }));
        EXPECT_EQ(calls(), (std::vector<Duration>{Duration{110ms}}));
    }

    TEST_F(SimManagerTest, NoTimeIsTakenAfterStop)
    {
        auto publisher = m_gazebo.Advertise<gz::msgs::Clock>(CLOCK_TOPIC);
        ASSERT_TRUE(publisher);
        ASSERT_TRUE(initAt(publisher, Duration{0ms}));

        m_sim.stop();
        PublishForAWhile(publisher, Duration{1s});

        EXPECT_EQ(logicalNow(), Duration{0ms});
    }

} // namespace
} // namespace quadrille::sim
