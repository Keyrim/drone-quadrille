#include "sim/services/sim_manager.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <gz/msgs/clock.pb.h>
#include <gz/transport/Node.hh>

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <string>
#include <thread>

namespace quadrille::sim
{
namespace
{

    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""s;
    using time::Duration;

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
                if (m_sim.logicalClockDriver().now() == simulatedTime)
                {
                    return true;
                }
                std::this_thread::sleep_for(10ms);
            }
            return false;
        }

        SimManager m_sim{CLOCK_TOPIC};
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
        EXPECT_EQ(m_sim.logicalClockDriver().now(), Duration{1500ms});
        EXPECT_TRUE(
            publishUntilReceived(publisher, Duration{std::chrono::microseconds{2'000'001}}));
    }

    TEST_F(SimManagerTest, InitFailsWithoutTheClockOfGazebo)
    {
        constexpr std::chrono::milliseconds shortTimeout{200};
        SimManager alone{"/quadrille/test/no_clock", shortTimeout};

        EXPECT_FALSE(alone.init());
    }

} // namespace
} // namespace quadrille::sim
