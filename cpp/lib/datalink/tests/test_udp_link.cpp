#include "capture_log_sink.hpp"
#include "manual_clock_driver.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/types/neighbour.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"

#include <gtest/gtest.h>

#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    using std::chrono_literals::operator""s;
    using SendResult = AbsLink::SendResult;
    using StartResult = AbsLink::StartResult;

    constexpr std::uint32_t LOOPBACK = INADDR_LOOPBACK;
    constexpr std::uint8_t FILL = 0xA5;

    /** @brief Keeps the frames a link gives, in order, for the thread of the test to wait for */
    class RecordingListener final : public AbsLinkListener
    {
      public:
        /** @brief A frame received and who it came from */
        struct Received
        {
            Neighbour from;
            std::vector<std::uint8_t> bytes;
        };

        void onFrame(Neighbour from, std::span<const std::uint8_t> frame) override
        {
            const std::scoped_lock guard{m_mutex};
            m_frames.push_back({from, {frame.begin(), frame.end()}});
            m_changed.notify_all();
        }

        /** @brief Wait for count frames; @return false after 2 s */
        bool waitFor(std::size_t count)
        {
            std::unique_lock guard{m_mutex};
            return m_changed.wait_for(guard, 2s, [&] { return m_frames.size() >= count; });
        }

        std::vector<Received> frames()
        {
            const std::scoped_lock guard{m_mutex};
            return m_frames;
        }

      private:
        std::mutex m_mutex;
        std::condition_variable m_changed;
        std::vector<Received> m_frames;
    };

    class UdpLinkTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
            ASSERT_TRUE(m_diag.init());
        }

        time::ManualClockDriver m_system;
        time::ManualClockDriver m_logical;
        time::TimeManager m_time{m_system, m_logical};
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{m_time, m_sink};
    };

    /** @brief The bytes of a frame of a size, all the same */
    std::vector<std::uint8_t> bytesOf(std::size_t size)
    {
        return std::vector<std::uint8_t>(size, FILL);
    }

    /** @brief Send bytes to a port of the laptop from a socket of the test, outside UdpLink */
    bool sendRaw(std::uint16_t port, const std::vector<std::uint8_t> &bytes)
    {
        const int raw = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (raw < 0)
        {
            return false;
        }
        sockaddr_in target{};
        target.sin_family = AF_INET;
        target.sin_addr.s_addr = htonl(LOOPBACK);
        target.sin_port = htons(port);
        // The interface of the sockets of POSIX is made of this cast.
        // NOLINTNEXTLINE(*-pro-type-reinterpret-cast)
        const auto *address = reinterpret_cast<const sockaddr *>(&target);
        const ssize_t sent = ::sendto(raw, bytes.data(), bytes.size(), 0, address, sizeof(target));
        ::close(raw);
        return sent >= 0 && static_cast<std::size_t>(sent) == bytes.size();
    }

    /** @brief The lines of a sink that hold a text */
    std::size_t countLines(const diag::CaptureLogSink &sink, std::string_view text)
    {
        return static_cast<std::size_t>(
            std::ranges::count_if(sink.lines, [text](const std::string &line) {
                return line.find(text) != std::string::npos;
            }));
    }

    TEST_F(UdpLinkTest, NeighbourOfPutsTheAddressThenThePort)
    {
        EXPECT_EQ(UdpLink::NeighbourOf(0x7F000001, 0x1234), 0x7F0000011234ULL);
    }

    TEST_F(UdpLinkTest, StartBindsAPortTheOsPicks)
    {
        UdpLink link{m_diag, 0, std::nullopt};
        RecordingListener listener;
        EXPECT_EQ(link.localPort(), 0);

        ASSERT_EQ(link.start(listener), StartResult::OK);

        EXPECT_NE(link.localPort(), 0);
    }

    TEST_F(UdpLinkTest, StartFailsForAPortAlreadyBound)
    {
        UdpLink first{m_diag, 0, std::nullopt};
        RecordingListener listener;
        ASSERT_EQ(first.start(listener), StartResult::OK);
        UdpLink second{m_diag, first.localPort(), std::nullopt};

        EXPECT_EQ(second.start(listener), StartResult::NO_SOCKET);
    }

    TEST_F(UdpLinkTest, BroadcastsAFrameToTheNeighbourItWasGiven)
    {
        UdpLink server{m_diag, 0, std::nullopt};
        RecordingListener serverListener;
        ASSERT_EQ(server.start(serverListener), StartResult::OK);
        const Neighbour serverNeighbour = UdpLink::NeighbourOf(LOOPBACK, server.localPort());
        UdpLink client{m_diag, 0, serverNeighbour};
        RecordingListener clientListener;
        ASSERT_EQ(client.start(clientListener), StartResult::OK);
        const std::vector<std::uint8_t> frame{1, 2, 3, 4};

        EXPECT_EQ(client.broadcast(frame), SendResult::OK);

        ASSERT_TRUE(serverListener.waitFor(1));
        const auto received = serverListener.frames();
        EXPECT_EQ(received[0].bytes, frame);
        EXPECT_EQ(received[0].from, UdpLink::NeighbourOf(LOOPBACK, client.localPort()));
    }

    TEST_F(UdpLinkTest, ABroadcastWithNoNeighbourGivenReachesNone)
    {
        UdpLink link{m_diag, 0, std::nullopt};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);

        EXPECT_EQ(link.broadcast(bytesOf(3)), SendResult::OK);
    }

    TEST_F(UdpLinkTest, AnswersTheNeighbourItHeard)
    {
        UdpLink server{m_diag, 0, std::nullopt};
        RecordingListener serverListener;
        ASSERT_EQ(server.start(serverListener), StartResult::OK);
        const Neighbour serverNeighbour = UdpLink::NeighbourOf(LOOPBACK, server.localPort());
        UdpLink client{m_diag, 0, serverNeighbour};
        RecordingListener clientListener;
        ASSERT_EQ(client.start(clientListener), StartResult::OK);
        ASSERT_EQ(client.send(serverNeighbour, bytesOf(3)), SendResult::OK);
        ASSERT_TRUE(serverListener.waitFor(1));
        const std::vector<std::uint8_t> answer{9, 8, 7};

        EXPECT_EQ(server.send(serverListener.frames()[0].from, answer), SendResult::OK);

        ASSERT_TRUE(clientListener.waitFor(1));
        EXPECT_EQ(clientListener.frames()[0].bytes, answer);
    }

    TEST_F(UdpLinkTest, DeliversAFrameOfTheLargestSize)
    {
        UdpLink server{m_diag, 0, std::nullopt};
        RecordingListener serverListener;
        ASSERT_EQ(server.start(serverListener), StartResult::OK);
        const Neighbour serverNeighbour = UdpLink::NeighbourOf(LOOPBACK, server.localPort());
        UdpLink client{m_diag, 0, serverNeighbour};
        RecordingListener clientListener;
        ASSERT_EQ(client.start(clientListener), StartResult::OK);

        EXPECT_EQ(client.send(serverNeighbour, bytesOf(BLOCK_SIZE)), SendResult::OK);

        ASSERT_TRUE(serverListener.waitFor(1));
        EXPECT_EQ(serverListener.frames()[0].bytes.size(), BLOCK_SIZE);
    }

    TEST_F(UdpLinkTest, RefusesToSendMoreThanAFrame)
    {
        UdpLink server{m_diag, 0, std::nullopt};
        RecordingListener serverListener;
        ASSERT_EQ(server.start(serverListener), StartResult::OK);
        const Neighbour serverNeighbour = UdpLink::NeighbourOf(LOOPBACK, server.localPort());
        UdpLink client{m_diag, 0, serverNeighbour};
        RecordingListener clientListener;
        ASSERT_EQ(client.start(clientListener), StartResult::OK);

        EXPECT_EQ(client.send(serverNeighbour, bytesOf(BLOCK_SIZE + 1)), SendResult::FAILED);
    }

    TEST_F(UdpLinkTest, DropsADatagramLongerThanAFrame)
    {
        UdpLink server{m_diag, 0, std::nullopt};
        RecordingListener listener;
        ASSERT_EQ(server.start(listener), StartResult::OK);

        ASSERT_TRUE(sendRaw(server.localPort(), bytesOf(BLOCK_SIZE + 1)));
        ASSERT_TRUE(sendRaw(server.localPort(), bytesOf(BLOCK_SIZE * 4)));
        ASSERT_TRUE(sendRaw(server.localPort(), bytesOf(2)));

        // Datagrams of one loopback socket arrive in order: the short one is the first given.
        ASSERT_TRUE(listener.waitFor(1));
        const auto received = listener.frames();
        ASSERT_EQ(received.size(), 1U);
        EXPECT_EQ(received[0].bytes.size(), 2U);
    }

    TEST_F(UdpLinkTest, CountsADatagramLongerThanABlock)
    {
        UdpLink server{m_diag, 0, std::nullopt};
        RecordingListener listener;
        ASSERT_EQ(server.start(listener), StartResult::OK);
        EXPECT_EQ(server.counters().droppedOversize, 0U);

        ASSERT_TRUE(sendRaw(server.localPort(), bytesOf(BLOCK_SIZE + 1)));
        // Datagrams of one loopback socket arrive in order: the short one comes after the long.
        ASSERT_TRUE(sendRaw(server.localPort(), bytesOf(2)));

        ASSERT_TRUE(listener.waitFor(1));
        EXPECT_EQ(server.counters().droppedOversize, 1U);
        EXPECT_EQ(listener.frames().size(), 1U);
    }

    /** @brief Send an oversize datagram then a valid one, from a socket of the test */
    bool sendOversizeThenValid(std::uint16_t port)
    {
        return sendRaw(port, bytesOf(BLOCK_SIZE + 1)) && sendRaw(port, bytesOf(2));
    }

    TEST_F(UdpLinkTest, LogsADatagramLongerThanAFrameOncePerSecondAtMost)
    {
        constexpr std::chrono::milliseconds MORE_THAN_A_PERIOD{1100};
        constexpr std::string_view DROPPED = "is dropped: longer than a frame";
        UdpLink server{m_diag, 0, std::nullopt};
        RecordingListener listener;
        ASSERT_EQ(server.start(listener), StartResult::OK);

        // Valid datagrams in between do not make the next oversize one logged again.
        ASSERT_TRUE(sendOversizeThenValid(server.localPort()));
        ASSERT_TRUE(sendOversizeThenValid(server.localPort()));
        ASSERT_TRUE(sendOversizeThenValid(server.localPort()));
        ASSERT_TRUE(listener.waitFor(3));
        EXPECT_EQ(countLines(m_sink, DROPPED), 1U);

        std::this_thread::sleep_for(MORE_THAN_A_PERIOD);
        ASSERT_TRUE(sendOversizeThenValid(server.localPort()));
        ASSERT_TRUE(listener.waitFor(4));
        EXPECT_EQ(countLines(m_sink, DROPPED), 2U);
    }

    TEST_F(UdpLinkTest, SendAfterStopFails)
    {
        UdpLink server{m_diag, 0, std::nullopt};
        RecordingListener serverListener;
        ASSERT_EQ(server.start(serverListener), StartResult::OK);
        const Neighbour serverNeighbour = UdpLink::NeighbourOf(LOOPBACK, server.localPort());
        UdpLink client{m_diag, 0, serverNeighbour};
        RecordingListener clientListener;
        ASSERT_EQ(client.start(clientListener), StartResult::OK);
        client.stop();

        EXPECT_EQ(client.send(serverNeighbour, bytesOf(2)), SendResult::FAILED);
        EXPECT_EQ(client.localPort(), 0);
    }

    TEST_F(UdpLinkTest, SendBeforeStartFails)
    {
        const Neighbour neighbour = UdpLink::NeighbourOf(LOOPBACK, 1);
        UdpLink client{m_diag, 0, neighbour};

        EXPECT_EQ(client.send(neighbour, bytesOf(2)), SendResult::FAILED);
    }

    TEST_F(UdpLinkTest, StartsAgainAfterStop)
    {
        UdpLink server{m_diag, 0, std::nullopt};
        RecordingListener listener;
        ASSERT_EQ(server.start(listener), StartResult::OK);
        server.stop();

        ASSERT_EQ(server.start(listener), StartResult::OK);

        EXPECT_NE(server.localPort(), 0);
    }

} // namespace
} // namespace quadrille::datalink
