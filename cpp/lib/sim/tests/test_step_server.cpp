#include "sim/constants/step_link.hpp"
#include "sim/models/step_answer.hpp"
#include "sim/models/step_frame.hpp"
#include "sim/models/step_hello.hpp"
#include "sim/models/step_welcome.hpp"
#include "sim/services/abs_step_transport.hpp"
#include "sim/services/step_channel.hpp"
#include "sim/services/step_server.hpp"
#include "sim/services/udp_step_transport.hpp"
#include "sim/services/unix_step_transport.hpp"
#include "sim/types/join_result.hpp"
#include "sim/types/step_frame_kind.hpp"
#include "sim/utilities/is_traced.hpp"

#include <gtest/gtest.h>

#include <signal.h> // NOLINT(*-deprecated-headers): kill() comes from it
#include <stdlib.h> // NOLINT(*-deprecated-headers): WIFSTOPPED() comes from it
#include <sys/ptrace.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace quadrille::sim
{
namespace
{

    using namespace std::chrono_literals;

    /** @brief The limit of an answer of the server of the tests */
    constexpr std::chrono::milliseconds LIMIT{50};

    /** @brief The longest a test waits for what must come */
    constexpr std::chrono::seconds PATIENCE{1};

    /** @brief The simulated time when a drone joins */
    constexpr std::chrono::nanoseconds TIME{5s};

    /** @brief The length of a step of the physics */
    constexpr std::chrono::nanoseconds STEP{1ms};

    /** @brief A name of the Unix socket that no other test program holds */
    std::string nameOfTheTest()
    {
        return "quadrille-sim-test/" + std::to_string(::getpid()) + "/" +
               testing::UnitTest::GetInstance()->current_test_info()->name();
    }

    /** @brief The transports of a server, one only */
    std::vector<std::unique_ptr<AbsStepTransport>> only(std::unique_ptr<AbsStepTransport> transport)
    {
        std::vector<std::unique_ptr<AbsStepTransport>> transports;
        transports.push_back(std::move(transport));
        return transports;
    }

    /**
     * @brief Connect a drone and say its hello, greet() called until it is answered
     * @param server The end of Gazebo
     * @param drone How the drone connects
     * @param welcome Set to the answer of the server
     * @param version The version of the protocol that the drone says
     * @return The channel of the drone, null when it could not connect
     */
    std::unique_ptr<StepChannel> join(StepServer &server,
                                      AbsStepTransport &drone,
                                      StepWelcome &welcome,
                                      std::uint32_t version = STEP_PROTOCOL_VERSION)
    {
        std::unique_ptr<StepChannel> channel;
        std::atomic<bool> done{false};
        // Over UDP, connect() waits for greet(): each has its thread.
        std::thread thread{[&channel, &done, &drone, &welcome, version] {
            if (drone.connect(channel) == AbsStepTransport::ConnectResult::OK)
            {
                EXPECT_EQ(channel->send(StepHello{.version = version, .pid = ::getpid()}),
                          StepChannel::SendResult::OK);
                EXPECT_EQ(channel->receive(welcome, PATIENCE), StepChannel::ReceiveResult::OK);
            }
            done = true;
        }};
        while (!done)
        {
            server.greet(TIME, STEP);
            std::this_thread::sleep_for(100us);
        }
        thread.join();
        EXPECT_NE(channel, nullptr);
        return channel;
    }

    /** @brief Read the next frame of the server */
    StepFrame frameOf(StepChannel &drone)
    {
        StepFrame frame;
        EXPECT_EQ(drone.receive(frame, PATIENCE), StepChannel::ReceiveResult::OK);
        return frame;
    }

    /** @brief Expect the end of the link */
    void expectClosed(StepChannel &drone)
    {
        StepFrame frame;
        EXPECT_EQ(drone.receive(frame, PATIENCE), StepChannel::ReceiveResult::CLOSED);
    }

    /** @brief Expect a drone to join with the time and the step given, then end its link */
    void expectJoins(StepServer &server, AbsStepTransport &drone)
    {
        EXPECT_FALSE(server.hasDrone());
        StepWelcome welcome{.result = JoinResult::BUSY};
        const std::unique_ptr<StepChannel> channel = join(server, drone, welcome);
        EXPECT_EQ(welcome.result, JoinResult::OK);
        EXPECT_EQ(welcome.version, STEP_PROTOCOL_VERSION);
        EXPECT_EQ(welcome.timeNs, TIME.count());
        EXPECT_EQ(welcome.stepNs, STEP.count());
        EXPECT_TRUE(server.hasDrone());
        server.end(StepFrameKind::WORLD_RESET);
    }

    /** @brief Read the answer of the server to a hello */
    StepWelcome welcomeOf(StepChannel &drone)
    {
        StepWelcome welcome;
        EXPECT_EQ(drone.receive(welcome, PATIENCE), StepChannel::ReceiveResult::OK);
        return welcome;
    }

    /** @brief Call greet() until the server sends something to a visitor, or for PATIENCE */
    void greetUntilHeard(StepServer &server, StepChannel &visitor)
    {
        const auto limit = std::chrono::steady_clock::now() + PATIENCE;
        StepWelcome welcome;
        while (visitor.receive(welcome, std::chrono::nanoseconds::zero()) ==
                   StepChannel::ReceiveResult::TIMEOUT &&
               std::chrono::steady_clock::now() < limit)
        {
            server.greet(TIME, STEP);
            std::this_thread::sleep_for(1ms);
        }
    }

    /** @brief Expect one frame of a step, then why the link ends, then its end */
    void expectEnded(StepChannel &drone, StepFrameKind reason)
    {
        EXPECT_EQ(frameOf(drone).kind, StepFrameKind::STEP);
        EXPECT_EQ(frameOf(drone).kind, reason);
        expectClosed(drone);
    }

    /** @brief Expect the wait that a frame tells: none for the first, which follows no answer */
    void expectWaited(const StepFrame &frame)
    {
        if (frame.number == 1)
        {
            EXPECT_EQ(frame.waitedNs, 0);
        }
        else
        {
            EXPECT_GE(frame.waitedNs, std::chrono::nanoseconds{1ms}.count());
        }
    }

    /** @brief Send the answer of a frame, with no speeds */
    void answerTo(StepChannel &drone, std::uint64_t number)
    {
        EXPECT_EQ(drone.send(StepAnswer{.number = number}), StepChannel::SendResult::OK);
    }

    /** @brief Be the program of a drone that takes a while to answer each of its frames */
    void answerFrames(StepChannel &drone, std::uint64_t frames)
    {
        for (std::uint64_t number = 1; number <= frames; ++number)
        {
            const StepFrame frame = frameOf(drone);
            EXPECT_EQ(frame.number, number);
            expectWaited(frame);
            // Twice the least wait expected: the server may start to wait after the frame came.
            std::this_thread::sleep_for(2ms);
            answerTo(drone, frame.number);
        }
    }

    class StepServerTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            m_drone = std::make_unique<UnixStepTransport>(nameOfTheTest());
            serve();
        }

        /** @brief Make the server of the test, and listen */
        void serve(std::function<bool(std::int32_t)> isHeld = isTraced)
        {
            m_server.reset();
            m_server = std::make_unique<StepServer>(
                only(std::make_unique<UnixStepTransport>(nameOfTheTest())),
                LIMIT,
                std::move(isHeld));
            ASSERT_EQ(m_server->listen(), 1U);
        }

        /** @brief Join a drone that is welcome */
        std::unique_ptr<StepChannel> joinDrone()
        {
            StepWelcome welcome{.result = JoinResult::BUSY};
            std::unique_ptr<StepChannel> channel = join(*m_server, *m_drone, welcome);
            EXPECT_EQ(welcome.result, JoinResult::OK);
            return channel;
        }

        std::unique_ptr<AbsStepTransport> m_drone; ///< Connects to m_server
        std::unique_ptr<StepServer> m_server;
        StepAnswer m_answer; ///< Given by the last waitForAnswer()
    };

    TEST_F(StepServerTest, WithNoDroneNothingIsAwaited)
    {
        m_server->greet(TIME, STEP);
        m_server->sendStep({});

        const auto start = std::chrono::steady_clock::now();
        EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::NOTHING);
        EXPECT_LT(std::chrono::steady_clock::now() - start, LIMIT);
        EXPECT_FALSE(m_server->hasDrone());
    }

    TEST_F(StepServerTest, ADroneJoins)
    {
        auto udp = std::make_unique<UdpStepTransport>(0);
        const UdpStepTransport &listener = *udp;
        std::vector<std::unique_ptr<AbsStepTransport>> transports =
            only(std::make_unique<UnixStepTransport>(nameOfTheTest() + "/both"));
        transports.push_back(std::move(udp));
        StepServer server{std::move(transports), LIMIT};
        ASSERT_EQ(server.listen(), 2U);

        UnixStepTransport unixDrone{nameOfTheTest() + "/both"};
        UdpStepTransport udpDrone{listener.port()};
        expectJoins(server, unixDrone);
        expectJoins(server, udpDrone);
    }

    TEST_F(StepServerTest, EachFrameIsAnsweredBeforeTheNext)
    {
        constexpr std::uint64_t FRAMES = 100;
        const std::unique_ptr<StepChannel> drone = joinDrone();
        ASSERT_NE(drone, nullptr);
        std::thread program{answerFrames, std::ref(*drone), FRAMES};

        for (std::uint64_t number = 1; number <= FRAMES; ++number)
        {
            m_server->sendStep({});
            EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::ANSWERED);
            EXPECT_EQ(m_answer.number, number);
        }
        program.join();
    }

    TEST_F(StepServerTest, TheSpeedsOfAnAnswerAreGiven)
    {
        const std::unique_ptr<StepChannel> drone = joinDrone();
        ASSERT_NE(drone, nullptr);
        const std::array<double, ROTORS> speeds{100.0, 200.0, 300.0, 400.0};

        m_server->sendStep({});
        ASSERT_EQ(drone->send(StepAnswer{.number = 1, .hasSpeeds = true, .speeds = speeds}),
                  StepChannel::SendResult::OK);

        ASSERT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::ANSWERED);
        EXPECT_TRUE(m_answer.hasSpeeds);
        EXPECT_EQ(m_answer.speeds, speeds);
    }

    TEST_F(StepServerTest, ASecondDroneIsTold)
    {
        const std::unique_ptr<StepChannel> first = joinDrone();
        ASSERT_NE(first, nullptr);

        StepWelcome welcome;
        const std::unique_ptr<StepChannel> second = join(*m_server, *m_drone, welcome);
        ASSERT_NE(second, nullptr);
        EXPECT_EQ(welcome.result, JoinResult::BUSY);
        expectClosed(*second);

        m_server->sendStep({});
        EXPECT_EQ(frameOf(*first).number, 1U);
        ASSERT_EQ(first->send(StepAnswer{.number = 1}), StepChannel::SendResult::OK);
        EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::ANSWERED);
    }

    TEST_F(StepServerTest, AnotherVersionIsTold)
    {
        StepWelcome welcome;
        const std::unique_ptr<StepChannel> drone =
            join(*m_server, *m_drone, welcome, STEP_PROTOCOL_VERSION + 1);
        ASSERT_NE(drone, nullptr);

        EXPECT_EQ(welcome.result, JoinResult::OTHER_VERSION);
        EXPECT_FALSE(m_server->hasDrone());
        expectClosed(*drone);
    }

    TEST_F(StepServerTest, ADroneThatLeavesIsToldOnce)
    {
        std::unique_ptr<StepChannel> drone = joinDrone();
        ASSERT_NE(drone, nullptr);
        m_server->sendStep({});

        drone.reset();

        EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::LEFT);
        EXPECT_FALSE(m_server->hasDrone());
        EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::NOTHING);
    }

    TEST_F(StepServerTest, ADroneThatLeavesWhilePausedFreesItsPlace)
    {
        std::unique_ptr<StepChannel> drone = joinDrone();
        ASSERT_NE(drone, nullptr);
        EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::NOTHING);

        drone.reset();

        EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::LEFT);
        EXPECT_NE(joinDrone(), nullptr);
    }

    TEST_F(StepServerTest, ADroneFoundGoneByAStepIsTold)
    {
        std::unique_ptr<StepChannel> drone = joinDrone();
        ASSERT_NE(drone, nullptr);
        drone.reset();

        m_server->sendStep({});

        EXPECT_FALSE(m_server->hasDrone());
        EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::LEFT);
        EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::NOTHING);
    }

    TEST_F(StepServerTest, ADroneTooLateIsDropped)
    {
        const std::unique_ptr<StepChannel> drone = joinDrone();
        ASSERT_NE(drone, nullptr);
        m_server->sendStep({});

        const auto start = std::chrono::steady_clock::now();
        EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::TOO_LATE);
        EXPECT_GE(std::chrono::steady_clock::now() - start, LIMIT);

        EXPECT_FALSE(m_server->hasDrone());
        expectEnded(*drone, StepFrameKind::TOO_LATE);
        EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::NOTHING);
    }

    TEST_F(StepServerTest, ADroneHeldByADebuggerIsAwaited)
    {
        constexpr int HELD = 3;
        std::unique_ptr<StepChannel> drone;
        int asked = 0;
        // The drone answers from the last limit that finds it held.
        serve([&drone, &asked](std::int32_t pid) {
            EXPECT_EQ(pid, ::getpid());
            if (++asked == HELD)
            {
                answerTo(*drone, 1);
            }
            return asked <= HELD;
        });
        drone = joinDrone();
        ASSERT_NE(drone, nullptr);
        m_server->sendStep({});

        const auto start = std::chrono::steady_clock::now();
        EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::ANSWERED);
        EXPECT_GE(std::chrono::steady_clock::now() - start, HELD * LIMIT);
        EXPECT_EQ(asked, HELD);
    }

    TEST_F(StepServerTest, AVisitorThatSaysNothingIsDropped)
    {
        std::unique_ptr<StepChannel> silent;
        ASSERT_EQ(m_drone->connect(silent), AbsStepTransport::ConnectResult::OK);
        const auto start = std::chrono::steady_clock::now();
        m_server->greet(TIME, STEP);
        // It holds no place: another one joins while it is heard.
        EXPECT_NE(joinDrone(), nullptr);

        greetUntilHeard(*m_server, *silent);

        EXPECT_GE(std::chrono::steady_clock::now() - start, LIMIT);
        expectClosed(*silent);
    }

    TEST_F(StepServerTest, TheFirstToComeTakesThePlace)
    {
        std::unique_ptr<StepChannel> first;
        std::unique_ptr<StepChannel> second;
        ASSERT_EQ(m_drone->connect(first), AbsStepTransport::ConnectResult::OK);
        m_server->greet(TIME, STEP);
        ASSERT_EQ(m_drone->connect(second), AbsStepTransport::ConnectResult::OK);
        m_server->greet(TIME, STEP);

        ASSERT_EQ(second->send(StepHello{}), StepChannel::SendResult::OK);
        ASSERT_EQ(first->send(StepHello{}), StepChannel::SendResult::OK);
        m_server->greet(TIME, STEP);

        EXPECT_EQ(welcomeOf(*first).result, JoinResult::OK);
        EXPECT_EQ(welcomeOf(*second).result, JoinResult::BUSY);
    }

    TEST_F(StepServerTest, ADroneIsNotHeldBackByTheKnocksGivenUp)
    {
        constexpr int GIVEN_UP = 3;
        auto udp = std::make_unique<UdpStepTransport>(0);
        const UdpStepTransport &listener = *udp;
        StepServer server{only(std::move(udp))};
        ASSERT_EQ(server.listen(), 1U);
        UdpStepTransport drone{listener.port()};
        // Nothing greets yet: each knock stays queued, and no one says hello for it.
        for (int knock = 0; knock < GIVEN_UP; ++knock)
        {
            std::unique_ptr<StepChannel> channel;
            ASSERT_EQ(drone.connect(channel), AbsStepTransport::ConnectResult::NO_GAZEBO);
        }

        const auto start = std::chrono::steady_clock::now();
        StepWelcome welcome{.result = JoinResult::BUSY};
        const std::unique_ptr<StepChannel> channel = join(server, drone, welcome);

        EXPECT_EQ(welcome.result, JoinResult::OK);
        EXPECT_LT(std::chrono::steady_clock::now() - start, ANSWER_TIMEOUT / 5);
    }

    TEST_F(StepServerTest, AnAnswerOfAnotherFrameEndsTheLink)
    {
        std::unique_ptr<StepChannel> drone = joinDrone();
        ASSERT_NE(drone, nullptr);
        m_server->sendStep({});
        ASSERT_EQ(drone->send(StepAnswer{.number = 2}), StepChannel::SendResult::OK);

        EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::LEFT);
        EXPECT_FALSE(m_server->hasDrone());
        EXPECT_EQ(frameOf(*drone).number, 1U);
        expectClosed(*drone);

        // Nor a message that is not an answer.
        drone = joinDrone();
        ASSERT_NE(drone, nullptr);
        m_server->sendStep({});
        ASSERT_EQ(drone->send(StepHello{}), StepChannel::SendResult::OK);
        EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::LEFT);
    }

    TEST_F(StepServerTest, TheEndSaysWhy)
    {
        std::unique_ptr<StepChannel> drone = joinDrone();
        ASSERT_NE(drone, nullptr);
        m_server->sendStep({});

        m_server->end(StepFrameKind::WORLD_RESET);

        EXPECT_FALSE(m_server->hasDrone());
        EXPECT_EQ(m_server->waitForAnswer(m_answer), StepServer::Wait::NOTHING);
        expectEnded(*drone, StepFrameKind::WORLD_RESET);

        drone = joinDrone();
        ASSERT_NE(drone, nullptr);
        m_server->sendStep({});
        EXPECT_EQ(frameOf(*drone).number, 1U);
    }

    TEST_F(StepServerTest, OneTransportTakenLeavesTheOther)
    {
        std::vector<std::unique_ptr<AbsStepTransport>> transports =
            only(std::make_unique<UnixStepTransport>(nameOfTheTest()));
        transports.push_back(std::make_unique<UdpStepTransport>(0));
        StepServer server{std::move(transports)};

        EXPECT_EQ(server.listen(), 1U);
    }

    /** @brief Whether this process has a tracer, as its own status says */
    bool thisProcessHasATracer()
    {
        std::ifstream status{"/proc/self/status"};
        std::string word;
        while (status >> word)
        {
            if (word == "TracerPid:")
            {
                status >> word;
                return word != "0";
            }
        }
        ADD_FAILURE() << "No TracerPid in the status";
        return false;
    }

    /**
     * @brief Start a child process traced by this one, stopped
     * @return Its process id, negative when it did not start or did not stop
     */
    auto startATracedChild()
    {
        const auto child = ::fork();
        if (child == 0)
        {
            // The interface of ptrace() of the system is variadic.
            ::ptrace(PTRACE_TRACEME, 0, nullptr, nullptr); // NOLINT(*-vararg)
            static_cast<void>(::raise(SIGSTOP));
            ::_exit(0);
        }
        int status = 0;
        const bool stopped =
            child > 0 && ::waitpid(child, &status, WUNTRACED) == child && WIFSTOPPED(status);
        return stopped ? child : -1;
    }

    TEST(IsTracedTest, SeesATracer)
    {
        const auto child = startATracedChild();
        ASSERT_GT(child, 0);

        EXPECT_TRUE(isTraced(child));
        EXPECT_EQ(isTraced(::getpid()), thisProcessHasATracer());
        EXPECT_FALSE(isTraced(std::numeric_limits<std::int32_t>::max()));

        ASSERT_EQ(::kill(child, SIGKILL), 0);
        int status = 0;
        ASSERT_EQ(::waitpid(child, &status, 0), child);
    }

} // namespace
} // namespace quadrille::sim
