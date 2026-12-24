#include "sim/models/step_answer.hpp"
#include "sim/models/step_frame.hpp"
#include "sim/models/step_hello.hpp"
#include "sim/models/step_welcome.hpp"
#include "sim/services/abs_step_transport.hpp"
#include "sim/services/step_channel.hpp"
#include "sim/services/unix_step_transport.hpp"
#include "sim/types/join_result.hpp"
#include "sim/utilities/step_socket_name.hpp"

#include <gtest/gtest.h>

#include <stdlib.h> // NOLINT(*-deprecated-headers): setenv() and unsetenv() come from it
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>

namespace quadrille::sim
{
namespace
{

    using namespace std::chrono_literals;

    /** @brief The longest a test waits for what must come */
    constexpr std::chrono::seconds PATIENCE{1};

    /** @brief The process id that the drone which crashes says */
    constexpr std::int32_t CRASHED_PID = 42;

    /** @brief A length that no name of a Unix socket holds */
    constexpr std::size_t TOO_LONG = 200;

    /** @brief The two ends of one link */
    struct Ends
    {
        std::unique_ptr<StepChannel> gazebo;
        std::unique_ptr<StepChannel> drone;
    };

    /** @brief A name of the Unix socket that no other test program holds */
    std::string nameOfTheTest()
    {
        return "quadrille-sim-test/" + std::to_string(::getpid()) + "/" +
               testing::UnitTest::GetInstance()->current_test_info()->name();
    }

    /** @brief Accept until a drone is there, or for PATIENCE */
    std::unique_ptr<StepChannel> acceptSoon(AbsStepTransport &gazebo)
    {
        const auto limit = std::chrono::steady_clock::now() + PATIENCE;
        std::unique_ptr<StepChannel> channel = gazebo.accept();
        while (channel == nullptr && std::chrono::steady_clock::now() < limit)
        {
            std::this_thread::sleep_for(1ms);
            channel = gazebo.accept();
        }
        return channel;
    }

    /**
     * @brief Start a child process that joins, says hello, then dies as in a crash
     * @param drone How the child connects
     * @return The process id of the child, negative when it did not start
     */
    auto startADroneThatCrashes(AbsStepTransport &drone)
    {
        const auto child = ::fork();
        if (child == 0)
        {
            std::unique_ptr<StepChannel> channel;
            if (drone.connect(channel) == AbsStepTransport::ConnectResult::OK)
            {
                static_cast<void>(channel->send(StepHello{.pid = CRASHED_PID}));
            }
            // No destructor runs: nothing says that the link ends.
            ::_exit(0);
        }
        return child;
    }

    /** @brief Expect the end of the link, then again */
    void expectClosed(StepChannel &channel)
    {
        StepHello hello;
        EXPECT_EQ(channel.receive(hello, PATIENCE), StepChannel::ReceiveResult::CLOSED);
        EXPECT_EQ(channel.receive(hello, PATIENCE), StepChannel::ReceiveResult::CLOSED);
    }

    class UnixStepTransportTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_EQ(m_gazebo.listen(), AbsStepTransport::ListenResult::OK);
        }

        /** @brief Connect a drone to the Gazebo of the test */
        Ends join()
        {
            Ends ends;
            EXPECT_EQ(m_drone.connect(ends.drone), AbsStepTransport::ConnectResult::OK);
            ends.gazebo = m_gazebo.accept();
            EXPECT_NE(ends.gazebo, nullptr);
            EXPECT_NE(ends.drone, nullptr);
            return ends;
        }

        UnixStepTransport m_gazebo{nameOfTheTest()}; ///< Listens
        UnixStepTransport m_drone{nameOfTheTest()};  ///< Connects to m_gazebo
    };

    TEST_F(UnixStepTransportTest, TheTwoEndsFindEachOther)
    {
        Ends ends = join();
        ASSERT_TRUE(ends.gazebo && ends.drone);

        const StepHello hello{.version = 7, .pid = 1234};
        ASSERT_EQ(ends.drone->send(hello), StepChannel::SendResult::OK);
        StepHello heard;
        ASSERT_EQ(ends.gazebo->receive(heard, PATIENCE), StepChannel::ReceiveResult::OK);
        EXPECT_EQ(heard.version, 7U);
        EXPECT_EQ(heard.pid, 1234);

        const StepWelcome welcome{.version = 7,
                                  .result = JoinResult::BUSY,
                                  .timeNs = 5,
                                  .stepNs = 1000000};
        ASSERT_EQ(ends.gazebo->send(welcome), StepChannel::SendResult::OK);
        StepWelcome answered;
        ASSERT_EQ(ends.drone->receive(answered, PATIENCE), StepChannel::ReceiveResult::OK);
        EXPECT_EQ(answered.version, 7U);
        EXPECT_EQ(answered.result, JoinResult::BUSY);
        EXPECT_EQ(answered.timeNs, 5);
        EXPECT_EQ(answered.stepNs, 1000000);
    }

    TEST_F(UnixStepTransportTest, WithNoGazeboNoConnection)
    {
        std::unique_ptr<StepChannel> channel;
        const auto start = std::chrono::steady_clock::now();
        UnixStepTransport alone{nameOfTheTest() + "/nobody"};
        EXPECT_EQ(alone.connect(channel), AbsStepTransport::ConnectResult::NO_GAZEBO);
        EXPECT_LT(std::chrono::steady_clock::now() - start, 500ms);
        EXPECT_EQ(channel, nullptr);
    }

    TEST_F(UnixStepTransportTest, AcceptNeverWaits)
    {
        const auto start = std::chrono::steady_clock::now();
        EXPECT_EQ(m_gazebo.accept(), nullptr);
        EXPECT_LT(std::chrono::steady_clock::now() - start, 100ms);
    }

    TEST_F(UnixStepTransportTest, ReceiveGivesUpAtItsLimit)
    {
        Ends ends = join();
        ASSERT_TRUE(ends.gazebo && ends.drone);

        StepHello hello;
        const auto start = std::chrono::steady_clock::now();
        EXPECT_EQ(ends.gazebo->receive(hello, 20ms), StepChannel::ReceiveResult::TIMEOUT);
        EXPECT_GE(std::chrono::steady_clock::now() - start, 20ms);
        EXPECT_EQ(ends.gazebo->receive(hello, 0ms), StepChannel::ReceiveResult::TIMEOUT);
    }

    TEST_F(UnixStepTransportTest, TheMessagesKeepTheirBounds)
    {
        Ends ends = join();
        ASSERT_TRUE(ends.gazebo && ends.drone);

        for (std::uint64_t number = 1; number <= 3; ++number)
        {
            ASSERT_EQ(ends.drone->send(StepAnswer{.number = number}), StepChannel::SendResult::OK);
        }
        for (std::uint64_t number = 1; number <= 3; ++number)
        {
            StepAnswer answer;
            ASSERT_EQ(ends.gazebo->receive(answer, PATIENCE), StepChannel::ReceiveResult::OK);
            EXPECT_EQ(answer.number, number);
        }
    }

    TEST_F(UnixStepTransportTest, AMessageOfAnotherSizeIsRefused)
    {
        Ends ends = join();
        ASSERT_TRUE(ends.gazebo && ends.drone);

        ASSERT_EQ(ends.drone->send(StepHello{}), StepChannel::SendResult::OK);
        StepFrame frame;
        EXPECT_EQ(ends.gazebo->receive(frame, PATIENCE), StepChannel::ReceiveResult::FAILED);
        // Longer than expected too.
        ASSERT_EQ(ends.drone->send(StepFrame{}), StepChannel::SendResult::OK);
        StepHello hello;
        EXPECT_EQ(ends.gazebo->receive(hello, PATIENCE), StepChannel::ReceiveResult::FAILED);
    }

    TEST_F(UnixStepTransportTest, TheEndOfTheOtherIsSeen)
    {
        Ends ends = join();
        ASSERT_TRUE(ends.gazebo && ends.drone);

        ends.drone.reset();

        expectClosed(*ends.gazebo);
    }

    TEST_F(UnixStepTransportTest, ACrashOfTheOtherIsSeen)
    {
        const auto child = startADroneThatCrashes(m_drone);
        ASSERT_GE(child, 0);
        const std::unique_ptr<StepChannel> channel = acceptSoon(m_gazebo);
        int status = 0;
        ASSERT_EQ(::waitpid(child, &status, 0), child);
        ASSERT_NE(channel, nullptr);

        StepHello hello;
        ASSERT_EQ(channel->receive(hello, PATIENCE), StepChannel::ReceiveResult::OK);
        EXPECT_EQ(hello.pid, CRASHED_PID);
        EXPECT_EQ(channel->send(StepHello{}), StepChannel::SendResult::CLOSED);
        expectClosed(*channel);
    }

    TEST_F(UnixStepTransportTest, TheLastMessageIsReadAfterTheOtherIsGone)
    {
        Ends ends = join();
        ASSERT_TRUE(ends.gazebo && ends.drone);

        ASSERT_EQ(ends.drone->send(StepAnswer{.number = 1}), StepChannel::SendResult::OK);
        ASSERT_EQ(ends.gazebo->send(StepAnswer{.number = 2}), StepChannel::SendResult::OK);
        ends.gazebo.reset();

        StepAnswer last;
        ASSERT_EQ(ends.drone->receive(last, PATIENCE), StepChannel::ReceiveResult::OK);
        EXPECT_EQ(last.number, 2U);
        expectClosed(*ends.drone);
    }

    TEST_F(UnixStepTransportTest, TheLastMessageIsReadAfterASendToTheOneGone)
    {
        Ends ends = join();
        ASSERT_TRUE(ends.gazebo && ends.drone);

        ASSERT_EQ(ends.gazebo->send(StepAnswer{.number = 2}), StepChannel::SendResult::OK);
        ends.gazebo.reset();
        static_cast<void>(ends.drone->send(StepAnswer{.number = 1}));

        StepAnswer last;
        ASSERT_EQ(ends.drone->receive(last, PATIENCE), StepChannel::ReceiveResult::OK);
        EXPECT_EQ(last.number, 2U);
        expectClosed(*ends.drone);
    }

    TEST_F(UnixStepTransportTest, APlaceTakenIsTold)
    {
        UnixStepTransport other{nameOfTheTest()};
        EXPECT_EQ(other.listen(), AbsStepTransport::ListenResult::TAKEN);
    }

    TEST_F(UnixStepTransportTest, SeveralDronesConnect)
    {
        Ends first = join();
        Ends second = join();
        ASSERT_TRUE(first.gazebo && first.drone && second.gazebo && second.drone);

        ASSERT_EQ(first.drone->send(StepAnswer{.number = 1}), StepChannel::SendResult::OK);
        ASSERT_EQ(second.drone->send(StepAnswer{.number = 2}), StepChannel::SendResult::OK);
        StepAnswer answer;
        ASSERT_EQ(second.gazebo->receive(answer, PATIENCE), StepChannel::ReceiveResult::OK);
        EXPECT_EQ(answer.number, 2U);
        ASSERT_EQ(first.gazebo->receive(answer, PATIENCE), StepChannel::ReceiveResult::OK);
        EXPECT_EQ(answer.number, 1U);
    }

    TEST(StepSocketNameTest, HoldsThePartitionAndTheDrone)
    {
        // The test program has one thread here.
        ASSERT_EQ(::setenv("GZ_PARTITION", "p", 1), 0); // NOLINT(concurrency-mt-unsafe)
        EXPECT_EQ(stepSocketNameOf("quad"), "quadrille-sim/p/quad");
        ASSERT_EQ(::unsetenv("GZ_PARTITION"), 0); // NOLINT(concurrency-mt-unsafe)
        EXPECT_EQ(stepSocketNameOf("quad"), "quadrille-sim//quad");
    }

    TEST(UnixStepTransportNameTest, ANameTooLongFails)
    {
        UnixStepTransport transport{std::string(TOO_LONG, 'x')};
        std::unique_ptr<StepChannel> channel;
        EXPECT_EQ(transport.listen(), AbsStepTransport::ListenResult::FAILED);
        EXPECT_EQ(transport.connect(channel), AbsStepTransport::ConnectResult::FAILED);
        EXPECT_EQ(channel, nullptr);
    }

} // namespace
} // namespace quadrille::sim
