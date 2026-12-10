#include "capture_log_sink.hpp"
#include "free_udp_port.hpp"
#include "manual_clock_driver.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/types/neighbour.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"

#include <gtest/gtest.h>

#include <ifaddrs.h>
#include <net/if.h> // IWYU pragma: keep, IFF_UP, IFF_BROADCAST and IFF_LOOPBACK
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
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
    /** @brief The wait after which a datagram that has not come is taken as never sent: the
     *         copies of a broadcast by the other interfaces of the laptop come within it */
    constexpr std::chrono::milliseconds QUIET{200};

    /** @brief Keeps the blocks a link gives, in order, for the thread of the test to wait for */
    class RecordingListener final : public AbsLinkListener
    {
      public:
        /** @brief A block received and who it came from */
        struct Received
        {
            Neighbour from;
            std::vector<std::uint8_t> bytes;
        };

        void onFrame(Neighbour from, std::span<const std::uint8_t> block) override
        {
            const std::scoped_lock guard{m_mutex};
            m_blocks.push_back({from, {block.begin(), block.end()}});
            m_changed.notify_all();
        }

        /** @brief Wait for count blocks; @return false after 2 s */
        bool waitFor(std::size_t count)
        {
            std::unique_lock guard{m_mutex};
            return m_changed.wait_for(guard, 2s, [&] { return m_blocks.size() >= count; });
        }

        std::vector<Received> blocks()
        {
            const std::scoped_lock guard{m_mutex};
            return m_blocks;
        }

      private:
        std::mutex m_mutex;
        std::condition_variable m_changed;
        std::vector<Received> m_blocks;
    };

    class UdpLinkTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
            ASSERT_TRUE(m_diag.init());
            ASSERT_NE(m_discoveryPort, 0);
        }

        time::ManualClockDriver m_system;
        time::ManualClockDriver m_logical;
        time::TimeManager m_time{m_system, m_logical};
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{m_time, m_sink};
        /** @brief The port of the discovery of this test only: the links of another test run at
         *         once never hear these */
        const std::uint16_t m_discoveryPort{freeUdpPort()};
    };

    /** @brief The bytes of a block of a size, all the same */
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

    /** @brief The IPv4 address of an entry of getifaddrs(), in host order */
    std::uint32_t ipv4Of(const sockaddr *address)
    {
        // The interface of getifaddrs() is made of this cast: the family says the type.
        // NOLINTNEXTLINE(*-pro-type-reinterpret-cast)
        return ntohl(reinterpret_cast<const sockaddr_in *>(address)->sin_addr.s_addr);
    }

    /** @brief The IPv4 interfaces of the laptop, as UdpLink reads them */
    struct Interfaces
    {
        std::size_t broadcasts{0};          ///< The interfaces up with a broadcast address
        std::optional<std::uint32_t> other; ///< An address of an interface up, not the loopback
    };

    Interfaces readInterfaces()
    {
        Interfaces interfaces;
        ifaddrs *first = nullptr;
        if (::getifaddrs(&first) != 0)
        {
            return interfaces;
        }
        for (const ifaddrs *entry = first; entry != nullptr; entry = entry->ifa_next)
        {
            if (entry->ifa_addr == nullptr || entry->ifa_addr->sa_family != AF_INET ||
                (entry->ifa_flags & IFF_UP) == 0U)
            {
                continue;
            }
            if ((entry->ifa_flags & IFF_BROADCAST) != 0U)
            {
                ++interfaces.broadcasts;
            }
            if ((entry->ifa_flags & IFF_LOOPBACK) == 0U && !interfaces.other.has_value())
            {
                interfaces.other = ipv4Of(entry->ifa_addr);
            }
        }
        ::freeifaddrs(first);
        return interfaces;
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

    TEST_F(UdpLinkTest, TheOsPicksTheDataPortAtStart)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        EXPECT_EQ(link.dataPort(), 0);

        ASSERT_EQ(link.start(listener), StartResult::OK);

        EXPECT_NE(link.dataPort(), 0);
        EXPECT_NE(link.dataPort(), m_discoveryPort);
    }

    TEST_F(UdpLinkTest, StartFailsWhenTheDiscoveryPortIsHeldUnshared)
    {
        const int holder = ::socket(AF_INET, SOCK_DGRAM, 0);
        ASSERT_GE(holder, 0);
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_ANY);
        address.sin_port = htons(m_discoveryPort);
        // The interface of the sockets of POSIX is made of this cast.
        // NOLINTNEXTLINE(*-pro-type-reinterpret-cast)
        ASSERT_EQ(::bind(holder, reinterpret_cast<sockaddr *>(&address), sizeof(address)), 0);
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;

        EXPECT_EQ(link.start(listener), StartResult::NO_SOCKET);

        EXPECT_EQ(link.dataPort(), 0);
        ::close(holder);
    }

    TEST_F(UdpLinkTest, TwoLinksOnOneDiscoveryPortBothReceiveABroadcast)
    {
        UdpLink a{m_diag, m_discoveryPort};
        UdpLink b{m_diag, m_discoveryPort};
        UdpLink c{m_diag, m_discoveryPort};
        RecordingListener aListener;
        RecordingListener bListener;
        RecordingListener cListener;
        ASSERT_EQ(a.start(aListener), StartResult::OK);
        ASSERT_EQ(b.start(bListener), StartResult::OK);
        ASSERT_EQ(c.start(cListener), StartResult::OK);
        const std::vector<std::uint8_t> block{1, 2, 3, 4};

        EXPECT_EQ(a.broadcast(block), SendResult::OK);

        ASSERT_TRUE(bListener.waitFor(1));
        ASSERT_TRUE(cListener.waitFor(1));
        std::this_thread::sleep_for(QUIET);
        // Once by each interface with a broadcast address, and once by the loopback.
        const std::size_t interfaces = readInterfaces().broadcasts + 1;
        for (RecordingListener *listener : {&bListener, &cListener})
        {
            const auto received = listener->blocks();
            EXPECT_LE(received.size(), interfaces);
            for (const auto &one : received)
            {
                EXPECT_EQ(one.bytes, block);
                EXPECT_EQ(one.from, UdpLink::NeighbourOf(LOOPBACK, a.dataPort()));
            }
        }
    }

    TEST_F(UdpLinkTest, ABlockGoesToTheDataPortOfItsNeighbourOnly)
    {
        UdpLink a{m_diag, m_discoveryPort};
        UdpLink b{m_diag, m_discoveryPort};
        UdpLink c{m_diag, m_discoveryPort};
        RecordingListener aListener;
        RecordingListener bListener;
        RecordingListener cListener;
        ASSERT_EQ(a.start(aListener), StartResult::OK);
        ASSERT_EQ(b.start(bListener), StartResult::OK);
        ASSERT_EQ(c.start(cListener), StartResult::OK);
        // A learns the neighbour of B from its broadcast, as a link layer does from a beacon.
        ASSERT_EQ(b.broadcast(bytesOf(1)), SendResult::OK);
        ASSERT_TRUE(aListener.waitFor(1));
        ASSERT_TRUE(cListener.waitFor(1));
        std::this_thread::sleep_for(QUIET);
        const Neighbour neighbourB = aListener.blocks()[0].from;
        const std::size_t bBefore = bListener.blocks().size();
        const std::size_t cBefore = cListener.blocks().size();
        const std::vector<std::uint8_t> block{9, 8, 7};

        EXPECT_EQ(a.send(neighbourB, block), SendResult::OK);

        ASSERT_TRUE(bListener.waitFor(bBefore + 1));
        std::this_thread::sleep_for(QUIET);
        const auto received = bListener.blocks();
        ASSERT_EQ(received.size(), bBefore + 1);
        EXPECT_EQ(received.back().bytes, block);
        EXPECT_EQ(received.back().from, UdpLink::NeighbourOf(LOOPBACK, a.dataPort()));
        EXPECT_EQ(cListener.blocks().size(), cBefore);
    }

    TEST_F(UdpLinkTest, APeerOnThisMachineIsNamedByTheLoopback)
    {
        UdpLink a{m_diag, m_discoveryPort};
        UdpLink b{m_diag, m_discoveryPort};
        RecordingListener aListener;
        RecordingListener bListener;
        ASSERT_EQ(a.start(aListener), StartResult::OK);
        ASSERT_EQ(b.start(bListener), StartResult::OK);
        // An address of the laptop other than the loopback, when it has one.
        const std::uint32_t address = readInterfaces().other.value_or(LOOPBACK);
        const std::vector<std::uint8_t> unicast{5, 5};
        const Neighbour neighbourA = UdpLink::NeighbourOf(LOOPBACK, a.dataPort());

        // A broadcast comes by every interface, each copy from the address of A on it.
        EXPECT_EQ(a.broadcast(bytesOf(1)), SendResult::OK);
        // A block sent to an address of the laptop comes from that address.
        EXPECT_EQ(a.send(UdpLink::NeighbourOf(address, b.dataPort()), unicast), SendResult::OK);

        ASSERT_TRUE(bListener.waitFor(2));
        std::this_thread::sleep_for(QUIET);
        const auto received = bListener.blocks();
        EXPECT_TRUE(std::ranges::all_of(received, [&](const RecordingListener::Received &one) {
            return one.from == neighbourA;
        }));
        EXPECT_TRUE(std::ranges::any_of(received, [&](const RecordingListener::Received &one) {
            return one.bytes == unicast;
        }));
    }

    TEST_F(UdpLinkTest, ABlockToThePortOfTheDiscoveryIsRefused)
    {
        constexpr std::string_view REFUSED = "to the port of the discovery";
        // The listeners outlive the links: a block sent here may come after the test.
        RecordingListener aListener;
        RecordingListener bListener;
        UdpLink a{m_diag, m_discoveryPort};
        UdpLink b{m_diag, m_discoveryPort};
        ASSERT_EQ(a.start(aListener), StartResult::OK);
        ASSERT_EQ(b.start(bListener), StartResult::OK);
        const Neighbour discovery = UdpLink::NeighbourOf(LOOPBACK, m_discoveryPort);

        // In unicast, one socket of the laptop only would get it: none is sent there.
        EXPECT_EQ(a.send(discovery, bytesOf(2)), SendResult::FAILED);
        EXPECT_EQ(a.send(discovery, bytesOf(2)), SendResult::FAILED);

        std::this_thread::sleep_for(QUIET);
        EXPECT_TRUE(aListener.blocks().empty());
        EXPECT_TRUE(bListener.blocks().empty());
        // Logged once per run of refusals.
        EXPECT_EQ(countLines(m_sink, REFUSED), 1U);
        // A block to the port of the data of a neighbour still goes.
        EXPECT_EQ(a.send(UdpLink::NeighbourOf(LOOPBACK, b.dataPort()), bytesOf(2)), SendResult::OK);
        ASSERT_TRUE(bListener.waitFor(1));
    }

    TEST_F(UdpLinkTest, DeliversABlockOfTheLargestSize)
    {
        UdpLink a{m_diag, m_discoveryPort};
        UdpLink b{m_diag, m_discoveryPort};
        RecordingListener aListener;
        RecordingListener bListener;
        ASSERT_EQ(a.start(aListener), StartResult::OK);
        ASSERT_EQ(b.start(bListener), StartResult::OK);

        EXPECT_EQ(a.send(UdpLink::NeighbourOf(LOOPBACK, b.dataPort()), bytesOf(BLOCK_SIZE)),
                  SendResult::OK);

        ASSERT_TRUE(bListener.waitFor(1));
        EXPECT_EQ(bListener.blocks()[0].bytes.size(), BLOCK_SIZE);
    }

    TEST_F(UdpLinkTest, RefusesToSendMoreThanABlock)
    {
        UdpLink a{m_diag, m_discoveryPort};
        UdpLink b{m_diag, m_discoveryPort};
        RecordingListener aListener;
        RecordingListener bListener;
        ASSERT_EQ(a.start(aListener), StartResult::OK);
        ASSERT_EQ(b.start(bListener), StartResult::OK);

        EXPECT_EQ(a.send(UdpLink::NeighbourOf(LOOPBACK, b.dataPort()), bytesOf(BLOCK_SIZE + 1)),
                  SendResult::FAILED);
        EXPECT_EQ(a.broadcast(bytesOf(BLOCK_SIZE + 1)), SendResult::FAILED);
    }

    TEST_F(UdpLinkTest, ADatagramLongerThanABlockIsDroppedAndCounted)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);
        EXPECT_EQ(link.counters().droppedOversize, 0U);

        // The loopback queues the datagrams to one port in the order they are sent: on each socket,
        // the short one comes after the long ones. Only this link holds the port of the discovery
        // here: it gets them in unicast.
        ASSERT_TRUE(sendRaw(link.dataPort(), bytesOf(BLOCK_SIZE + 1)));
        ASSERT_TRUE(sendRaw(link.dataPort(), bytesOf(BLOCK_SIZE * 4)));
        ASSERT_TRUE(sendRaw(link.dataPort(), bytesOf(2)));
        ASSERT_TRUE(sendRaw(m_discoveryPort, bytesOf(BLOCK_SIZE + 1)));
        ASSERT_TRUE(sendRaw(m_discoveryPort, bytesOf(2)));

        ASSERT_TRUE(listener.waitFor(2));
        EXPECT_EQ(link.counters().droppedOversize, 3U);
        const auto received = listener.blocks();
        ASSERT_EQ(received.size(), 2U);
        EXPECT_EQ(received[0].bytes.size(), 2U);
        EXPECT_EQ(received[1].bytes.size(), 2U);
    }

    /** @brief Send an oversize datagram then a valid one, from a socket of the test */
    bool sendOversizeThenValid(std::uint16_t port)
    {
        return sendRaw(port, bytesOf(BLOCK_SIZE + 1)) && sendRaw(port, bytesOf(2));
    }

    TEST_F(UdpLinkTest, LogsADatagramLongerThanABlockOncePerSecondAtMost)
    {
        constexpr std::chrono::milliseconds MORE_THAN_A_PERIOD{1100};
        constexpr std::string_view DROPPED = "is dropped: longer than a block";
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);

        // Valid datagrams in between do not make the next oversize one logged again.
        ASSERT_TRUE(sendOversizeThenValid(link.dataPort()));
        ASSERT_TRUE(sendOversizeThenValid(link.dataPort()));
        ASSERT_TRUE(sendOversizeThenValid(link.dataPort()));
        ASSERT_TRUE(listener.waitFor(3));
        EXPECT_EQ(countLines(m_sink, DROPPED), 1U);

        std::this_thread::sleep_for(MORE_THAN_A_PERIOD);
        ASSERT_TRUE(sendOversizeThenValid(link.dataPort()));
        ASSERT_TRUE(listener.waitFor(4));
        EXPECT_EQ(countLines(m_sink, DROPPED), 2U);
    }

    TEST_F(UdpLinkTest, ASendAfterStopFails)
    {
        UdpLink a{m_diag, m_discoveryPort};
        UdpLink b{m_diag, m_discoveryPort};
        RecordingListener aListener;
        RecordingListener bListener;
        ASSERT_EQ(a.start(aListener), StartResult::OK);
        ASSERT_EQ(b.start(bListener), StartResult::OK);
        const Neighbour neighbourB = UdpLink::NeighbourOf(LOOPBACK, b.dataPort());
        a.stop();

        EXPECT_EQ(a.send(neighbourB, bytesOf(2)), SendResult::FAILED);
        EXPECT_EQ(a.send(neighbourB, bytesOf(2)), SendResult::FAILED);
        EXPECT_EQ(a.broadcast(bytesOf(2)), SendResult::FAILED);
        EXPECT_EQ(a.broadcast(bytesOf(2)), SendResult::FAILED);

        EXPECT_EQ(a.dataPort(), 0);
        // Logged once per run of failures, each way of sending its own.
        EXPECT_EQ(countLines(m_sink, "a block was not sent"), 1U);
        EXPECT_EQ(countLines(m_sink, "a broadcast was not sent"), 1U);
    }

    TEST_F(UdpLinkTest, ASendBeforeStartFails)
    {
        UdpLink link{m_diag, m_discoveryPort};

        EXPECT_EQ(link.send(UdpLink::NeighbourOf(LOOPBACK, 1), bytesOf(2)), SendResult::FAILED);
        EXPECT_EQ(link.broadcast(bytesOf(2)), SendResult::FAILED);
    }

    TEST_F(UdpLinkTest, StartsAgainAfterStop)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);
        link.stop();

        ASSERT_EQ(link.start(listener), StartResult::OK);

        EXPECT_NE(link.dataPort(), 0);
    }

} // namespace
} // namespace quadrille::datalink
