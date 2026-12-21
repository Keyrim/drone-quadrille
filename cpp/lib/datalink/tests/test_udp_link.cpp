#include "capture_log_sink.hpp"
#include "free_udp_port.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/types/neighbour.hpp"
#include "diag/services/diag_manager.hpp"

#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <ifaddrs.h>
#include <net/if.h> // IWYU pragma: keep, IFF_UP, IFF_BROADCAST and IFF_LOOPBACK
#include <netinet/in.h>
#include <sys/poll.h>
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
    /** @brief The first byte of a datagram, as the protocol gives it, written here again so that
     *         the tests check the value the links send */
    constexpr std::uint8_t FORMAT = 0xB1;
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

        /** @brief Nothing: a UdpLink gives its blocks from its own thread */
        void onReceiveDue() override
        {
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
            ASSERT_TRUE(m_diag.init());
            ASSERT_NE(m_discoveryPort, 0);
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{{.system = m_system, .logical = m_logical}, m_sink};
        /** @brief The port of the discovery of this test only: the links of another test run at
         *         once never hear these */
        const std::uint16_t m_discoveryPort{freeUdpPort()};
    };

    /** @brief The bytes of a block of a size, all the same */
    std::vector<std::uint8_t> bytesOf(std::size_t size, std::uint8_t fill = FILL)
    {
        return std::vector<std::uint8_t>(size, fill);
    }

    /** @brief A datagram as a link sends it, written here byte by byte: the format byte, then each
     *         block after its length */
    std::vector<std::uint8_t> datagramOf(const std::vector<std::vector<std::uint8_t>> &blocks)
    {
        std::vector<std::uint8_t> datagram{FORMAT};
        for (const std::vector<std::uint8_t> &block : blocks)
        {
            datagram.push_back(static_cast<std::uint8_t>(block.size()));
            datagram.insert(datagram.end(), block.begin(), block.end());
        }
        return datagram;
    }

    /** @brief A datagram well formed of a size, 3 bytes at least: the format byte, then blocks of
     *         BLOCK_SIZE bytes at most, the last ones shorter so that it ends at the size */
    std::vector<std::uint8_t> datagramOfSize(std::size_t size)
    {
        std::vector<std::uint8_t> datagram{FORMAT};
        std::size_t left = size - 1;
        while (left > 0)
        {
            std::size_t length = std::min(BLOCK_SIZE, left - 1);
            // One byte left alone could not hold a block: this one leaves two.
            if (left - 1 - length == 1)
            {
                --length;
            }
            datagram.push_back(static_cast<std::uint8_t>(length));
            datagram.insert(datagram.end(), length, FILL);
            left -= 1 + length;
        }
        return datagram;
    }

    /** @brief The blocks of a datagram well formed */
    std::size_t blocksIn(const std::vector<std::uint8_t> &datagram)
    {
        std::size_t blocks = 0;
        for (std::size_t at = 1; at < datagram.size(); at += 1 + datagram[at])
        {
            ++blocks;
        }
        return blocks;
    }

    /** @brief The blocks of the largest size that fit in one datagram of the largest size, each
     *         of its own bytes */
    std::vector<std::vector<std::uint8_t>> largestBlocksOfOneDatagram()
    {
        // The format byte, then each block after its length.
        const std::size_t fit = (UDP_DATAGRAM_SIZE - 1) / (1 + BLOCK_SIZE);
        std::vector<std::vector<std::uint8_t>> blocks;
        blocks.reserve(fit);
        for (std::size_t i = 0; i < fit; ++i)
        {
            blocks.push_back(bytesOf(BLOCK_SIZE, static_cast<std::uint8_t>(i)));
        }
        return blocks;
    }

    /** @brief A socket of the test, outside UdpLink, that reads the datagrams themselves */
    class RawPeer
    {
      public:
        /**
         * @brief Open the socket, bound to a port of every address and shared (SO_REUSEADDR), as
         *        the socket of the discovery of a link is
         * @param port The port, 0 for one the system picks
         */
        explicit RawPeer(std::uint16_t port = 0)
            : m_socket(::socket(AF_INET, SOCK_DGRAM, 0))
        {
            if (m_socket < 0)
            {
                return;
            }
            sockaddr_in address{};
            address.sin_family = AF_INET;
            address.sin_addr.s_addr = htonl(INADDR_ANY);
            address.sin_port = htons(port);
            socklen_t length = sizeof(address);
            const int on = 1;
            // The interface of the sockets of POSIX is made of this cast.
            // NOLINTNEXTLINE(*-pro-type-reinterpret-cast)
            auto *generic = reinterpret_cast<sockaddr *>(&address);
            // NOLINTNEXTLINE(misc-include-cleaner): both come from <sys/socket.h>
            if (::setsockopt(m_socket, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on)) == 0 &&
                ::bind(m_socket, generic, sizeof(address)) == 0 &&
                ::getsockname(m_socket, generic, &length) == 0)
            {
                m_port = ntohs(address.sin_port);
            }
        }

        ~RawPeer()
        {
            if (m_socket >= 0)
            {
                ::close(m_socket);
            }
        }

        RawPeer(const RawPeer &) = delete;
        RawPeer(RawPeer &&) = delete;
        RawPeer &operator=(const RawPeer &) = delete;
        RawPeer &operator=(RawPeer &&) = delete;

        /** @brief The port bound, 0 when the socket is not ready */
        [[nodiscard]] std::uint16_t port() const
        {
            return m_port;
        }

        /** @brief The neighbour a link sends to, to reach this socket */
        [[nodiscard]] Neighbour neighbour() const
        {
            return UdpLink::NeighbourOf(LOOPBACK, m_port);
        }

        /** @brief Wait for a datagram; @return it, or none when none came within the wait */
        std::optional<std::vector<std::uint8_t>> receive(std::chrono::milliseconds wait)
        {
            pollfd ready{.fd = m_socket, .events = POLLIN, .revents = 0};
            if (::poll(&ready, 1, static_cast<int>(wait.count())) <= 0)
            {
                return std::nullopt;
            }
            // One byte more than the largest datagram tells a longer one.
            std::vector<std::uint8_t> datagram(UDP_DATAGRAM_SIZE + 1);
            const ssize_t received = ::recv(m_socket, datagram.data(), datagram.size(), 0);
            if (received < 0)
            {
                return std::nullopt;
            }
            datagram.resize(static_cast<std::size_t>(received));
            return datagram;
        }

      private:
        int m_socket;            ///< The socket, or -1 when it could not be opened
        std::uint16_t m_port{0}; ///< The port bound, in host order
    };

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
        EXPECT_EQ(a.flush(), 0U);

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
        EXPECT_EQ(a.flush(), 0U);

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
        // The blocks refused were never held: none is counted at the flush.
        EXPECT_EQ(a.flush(), 0U);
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
        EXPECT_EQ(a.flush(), 0U);

        ASSERT_TRUE(bListener.waitFor(1));
        EXPECT_EQ(bListener.blocks()[0].bytes, bytesOf(BLOCK_SIZE));
    }

    TEST_F(UdpLinkTest, PacksAsManyBlocksAsFitInOneDatagram)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);
        RawPeer peer;
        ASSERT_NE(peer.port(), 0);
        const std::vector<std::vector<std::uint8_t>> blocks = largestBlocksOfOneDatagram();
        // One block more would not fit.
        ASSERT_GT(datagramOf(blocks).size() + 1 + BLOCK_SIZE, UDP_DATAGRAM_SIZE);

        EXPECT_TRUE(std::ranges::all_of(blocks, [&](const std::vector<std::uint8_t> &block) {
            return link.send(peer.neighbour(), block) == SendResult::OK;
        }));
        EXPECT_FALSE(peer.receive(QUIET).has_value());
        EXPECT_EQ(link.flush(), 0U);

        EXPECT_EQ(peer.receive(2s), datagramOf(blocks));
        EXPECT_FALSE(peer.receive(QUIET).has_value());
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
        EXPECT_EQ(a.flush(), 0U);
    }

    TEST_F(UdpLinkTest, RefusesToSendAnEmptyBlock)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);
        RawPeer peer;
        ASSERT_NE(peer.port(), 0);

        // A length of 0 would make the whole datagram dropped where it arrives.
        EXPECT_EQ(link.send(peer.neighbour(), {}), SendResult::FAILED);
        EXPECT_EQ(link.broadcast({}), SendResult::FAILED);
        EXPECT_EQ(link.flush(), 0U);

        EXPECT_FALSE(peer.receive(QUIET).has_value());
    }

    TEST_F(UdpLinkTest, ADatagramOfTheLargestSizeIsTaken)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);
        const std::vector<std::uint8_t> largest = datagramOfSize(UDP_DATAGRAM_SIZE);
        ASSERT_EQ(largest.size(), UDP_DATAGRAM_SIZE);

        ASSERT_TRUE(sendRaw(link.dataPort(), largest));

        ASSERT_TRUE(listener.waitFor(blocksIn(largest)));
        std::size_t bytes = 1;
        for (const RecordingListener::Received &one : listener.blocks())
        {
            bytes += 1 + one.bytes.size();
        }
        EXPECT_EQ(bytes, UDP_DATAGRAM_SIZE);
        EXPECT_EQ(link.counters().droppedOversize, 0U);
        EXPECT_EQ(link.counters().droppedMalformed, 0U);
    }

    TEST_F(UdpLinkTest, ADatagramLongerThanTheLargestIsDroppedAndCounted)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);
        EXPECT_EQ(link.counters().droppedOversize, 0U);
        const std::vector<std::uint8_t> valid = datagramOf({bytesOf(2)});

        // The loopback queues the datagrams to one port in the order they are sent: on each socket,
        // the valid one comes after the long ones, which are dropped for their size only. Only this
        // link holds the port of the discovery here: it gets them in unicast.
        ASSERT_TRUE(sendRaw(link.dataPort(), datagramOfSize(UDP_DATAGRAM_SIZE + 1)));
        ASSERT_TRUE(sendRaw(link.dataPort(), bytesOf(UDP_DATAGRAM_SIZE * 4)));
        ASSERT_TRUE(sendRaw(link.dataPort(), valid));
        ASSERT_TRUE(sendRaw(m_discoveryPort, datagramOfSize(UDP_DATAGRAM_SIZE + 1)));
        ASSERT_TRUE(sendRaw(m_discoveryPort, valid));

        ASSERT_TRUE(listener.waitFor(2));
        EXPECT_EQ(link.counters().droppedOversize, 3U);
        EXPECT_EQ(link.counters().droppedMalformed, 0U);
        const auto received = listener.blocks();
        ASSERT_EQ(received.size(), 2U);
        EXPECT_EQ(received[0].bytes, bytesOf(2));
        EXPECT_EQ(received[1].bytes, bytesOf(2));
    }

    /** @brief Send an oversize datagram then a valid one, from a socket of the test */
    bool sendOversizeThenValid(std::uint16_t port)
    {
        return sendRaw(port, datagramOfSize(UDP_DATAGRAM_SIZE + 1)) &&
               sendRaw(port, datagramOf({bytesOf(2)}));
    }

    TEST_F(UdpLinkTest, LogsADatagramLongerThanTheLargestOncePerSecondAtMost)
    {
        constexpr std::chrono::milliseconds MORE_THAN_A_PERIOD{1100};
        constexpr std::string_view DROPPED = "bytes is dropped: longer than";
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
        // The blocks refused were never held: none is counted at the flush.
        EXPECT_EQ(a.flush(), 0U);
        // Logged once per run of failures, each way of sending its own.
        EXPECT_EQ(countLines(m_sink, "a block was not sent"), 1U);
        EXPECT_EQ(countLines(m_sink, "a broadcast was not sent"), 1U);
    }

    TEST_F(UdpLinkTest, ASendBeforeStartFails)
    {
        UdpLink link{m_diag, m_discoveryPort};

        EXPECT_EQ(link.send(UdpLink::NeighbourOf(LOOPBACK, 1), bytesOf(2)), SendResult::FAILED);
        EXPECT_EQ(link.broadcast(bytesOf(2)), SendResult::FAILED);
        EXPECT_EQ(link.flush(), 0U);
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

    TEST_F(UdpLinkTest, SendHoldsTheBlocksUntilTheFlush)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);
        RawPeer peer;
        ASSERT_NE(peer.port(), 0);

        EXPECT_EQ(link.send(peer.neighbour(), std::vector<std::uint8_t>{1, 2}), SendResult::OK);
        EXPECT_EQ(link.send(peer.neighbour(), std::vector<std::uint8_t>{3, 4, 5}), SendResult::OK);
        EXPECT_FALSE(peer.receive(QUIET).has_value());

        EXPECT_EQ(link.flush(), 0U);

        const std::vector<std::uint8_t> both{0xB1, 2, 1, 2, 3, 3, 4, 5};
        EXPECT_EQ(peer.receive(2s), both);
        EXPECT_FALSE(peer.receive(QUIET).has_value());
        // Nothing is held any more.
        EXPECT_EQ(link.flush(), 0U);
        EXPECT_FALSE(peer.receive(QUIET).has_value());
    }

    TEST_F(UdpLinkTest, ABlockThatDoesNotFitSendsTheHeldDatagramFirst)
    {
        UdpLink link{m_diag, m_discoveryPort, ONE_BLOCK_DATAGRAM_SIZE};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);
        RawPeer peer;
        ASSERT_NE(peer.port(), 0);
        const std::vector<std::uint8_t> first = bytesOf(BLOCK_SIZE, 1);
        const std::vector<std::uint8_t> second = bytesOf(BLOCK_SIZE, 2);
        const std::vector<std::uint8_t> third = bytesOf(BLOCK_SIZE, 3);

        EXPECT_EQ(link.send(peer.neighbour(), first), SendResult::OK);
        EXPECT_FALSE(peer.receive(QUIET).has_value());
        EXPECT_EQ(link.send(peer.neighbour(), second), SendResult::OK);
        EXPECT_EQ(peer.receive(2s), datagramOf({first}));
        EXPECT_EQ(link.send(peer.neighbour(), third), SendResult::OK);
        EXPECT_EQ(peer.receive(2s), datagramOf({second}));
        EXPECT_FALSE(peer.receive(QUIET).has_value());

        EXPECT_EQ(link.flush(), 0U);

        EXPECT_EQ(peer.receive(2s), datagramOf({third}));
        EXPECT_FALSE(peer.receive(QUIET).has_value());
    }

    TEST_F(UdpLinkTest, ALinkOfOneBlockSendsEachSmallBlockInItsOwnDatagram)
    {
        UdpLink link{m_diag, m_discoveryPort, ONE_BLOCK_DATAGRAM_SIZE};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);
        RawPeer peer;
        ASSERT_NE(peer.port(), 0);
        const std::vector<std::uint8_t> first{1, 2};
        const std::vector<std::uint8_t> second{3};

        // One block per datagram, as before the packing: an ACK as any other block.
        EXPECT_EQ(link.send(peer.neighbour(), first), SendResult::OK);
        EXPECT_EQ(link.send(peer.neighbour(), second), SendResult::OK);
        EXPECT_EQ(peer.receive(2s), datagramOf({first}));
        EXPECT_EQ(link.flush(), 0U);

        EXPECT_EQ(peer.receive(2s), datagramOf({second}));
        EXPECT_FALSE(peer.receive(QUIET).has_value());
    }

    TEST_F(UdpLinkTest, BlocksToTwoNeighboursInTurnReachEachItsOwn)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);
        RawPeer a;
        RawPeer b;
        ASSERT_NE(a.port(), 0);
        ASSERT_NE(b.port(), 0);
        const std::vector<std::uint8_t> a1{0xA1};
        const std::vector<std::uint8_t> b1{0xB1, 0xB1};
        const std::vector<std::uint8_t> a2{0xA2, 0xA2, 0xA2};
        const std::vector<std::uint8_t> b2{0xB2};

        // As a backend sends to several drones within one turn.
        EXPECT_EQ(link.send(a.neighbour(), a1), SendResult::OK);
        EXPECT_EQ(link.send(b.neighbour(), b1), SendResult::OK);
        EXPECT_EQ(link.send(a.neighbour(), a2), SendResult::OK);
        EXPECT_EQ(link.send(b.neighbour(), b2), SendResult::OK);
        EXPECT_EQ(link.flush(), 0U);

        EXPECT_EQ(a.receive(2s), datagramOf({a1}));
        EXPECT_EQ(a.receive(2s), datagramOf({a2}));
        EXPECT_EQ(b.receive(2s), datagramOf({b1}));
        EXPECT_EQ(b.receive(2s), datagramOf({b2}));
        EXPECT_FALSE(a.receive(QUIET).has_value());
        EXPECT_FALSE(b.receive(QUIET).has_value());
    }

    TEST_F(UdpLinkTest, ABroadcastGoesAloneAtOnceWhileADatagramIsHeld)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);
        RawPeer peer;
        // Shares the port of the discovery with the link, as the other links of the laptop do.
        RawPeer discovery{m_discoveryPort};
        ASSERT_NE(peer.port(), 0);
        ASSERT_EQ(discovery.port(), m_discoveryPort);
        const std::vector<std::uint8_t> held{1, 2};
        const std::vector<std::uint8_t> beacon{3, 4, 5};

        EXPECT_EQ(link.send(peer.neighbour(), held), SendResult::OK);
        EXPECT_EQ(link.broadcast(beacon), SendResult::OK);

        EXPECT_EQ(discovery.receive(2s), datagramOf({beacon}));
        EXPECT_FALSE(peer.receive(QUIET).has_value());
        EXPECT_EQ(link.flush(), 0U);
        EXPECT_EQ(peer.receive(2s), datagramOf({held}));
    }

    TEST_F(UdpLinkTest, ADatagramOfTheOldFormatIsDroppedAndCounted)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);

        // A BEACON as the links sent it, one block per datagram with no format byte. The valid
        // datagram after it comes after it.
        ASSERT_TRUE(sendRaw(link.dataPort(), {0x08, 2, 0, 0, 0, 1}));
        ASSERT_TRUE(sendRaw(link.dataPort(), datagramOf({{7}})));

        ASSERT_TRUE(listener.waitFor(1));
        const auto received = listener.blocks();
        ASSERT_EQ(received.size(), 1U);
        EXPECT_EQ(received[0].bytes, std::vector<std::uint8_t>{7});
        EXPECT_EQ(link.counters().droppedMalformed, 1U);
        EXPECT_EQ(link.counters().droppedOversize, 0U);
    }

    TEST_F(UdpLinkTest, ADatagramWithACutBlockIsDroppedWhole)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);

        // Its first block is whole; its second has one byte of two.
        ASSERT_TRUE(sendRaw(link.dataPort(), {0xB1, 3, 1, 2, 3, 2, 4}));
        ASSERT_TRUE(sendRaw(link.dataPort(), datagramOf({{7}})));

        ASSERT_TRUE(listener.waitFor(1));
        const auto received = listener.blocks();
        ASSERT_EQ(received.size(), 1U);
        EXPECT_EQ(received[0].bytes, std::vector<std::uint8_t>{7});
        EXPECT_EQ(link.counters().droppedMalformed, 1U);
    }

    TEST_F(UdpLinkTest, ADatagramWithABadLengthOrNoBlockIsDroppedWhole)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);
        constexpr auto PAST_A_BLOCK = static_cast<std::uint8_t>(BLOCK_SIZE + 1);
        std::vector<std::uint8_t> pastABlock{FORMAT, 1, FILL, PAST_A_BLOCK};
        pastABlock.insert(pastABlock.end(), PAST_A_BLOCK, FILL);

        // Each has a whole block first, but for the last, which has none.
        ASSERT_TRUE(sendRaw(link.dataPort(), {FORMAT, 1, FILL, 0}));
        ASSERT_TRUE(sendRaw(link.dataPort(), pastABlock));
        ASSERT_TRUE(sendRaw(link.dataPort(), {FORMAT}));
        ASSERT_TRUE(sendRaw(link.dataPort(), datagramOf({{7}})));

        ASSERT_TRUE(listener.waitFor(1));
        const auto received = listener.blocks();
        ASSERT_EQ(received.size(), 1U);
        EXPECT_EQ(received[0].bytes, std::vector<std::uint8_t>{7});
        EXPECT_EQ(link.counters().droppedMalformed, 3U);
    }

    /** @brief Send a datagram whose blocks do not cut then a valid one, from a socket of the test
     */
    bool sendMalformedThenValid(std::uint16_t port)
    {
        return sendRaw(port, {FORMAT, 2, 1}) && sendRaw(port, datagramOf({bytesOf(2)}));
    }

    TEST_F(UdpLinkTest, LogsADatagramThatDoesNotCutOncePerSecondAtMost)
    {
        constexpr std::chrono::milliseconds MORE_THAN_A_PERIOD{1100};
        constexpr std::string_view DROPPED = "is dropped: its blocks do not cut";
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);

        // Valid datagrams in between do not make the next one that does not cut logged again.
        ASSERT_TRUE(sendMalformedThenValid(link.dataPort()));
        ASSERT_TRUE(sendMalformedThenValid(link.dataPort()));
        ASSERT_TRUE(sendMalformedThenValid(link.dataPort()));
        ASSERT_TRUE(listener.waitFor(3));
        EXPECT_EQ(countLines(m_sink, DROPPED), 1U);

        std::this_thread::sleep_for(MORE_THAN_A_PERIOD);
        ASSERT_TRUE(sendMalformedThenValid(link.dataPort()));
        ASSERT_TRUE(listener.waitFor(4));
        EXPECT_EQ(countLines(m_sink, DROPPED), 2U);
        EXPECT_EQ(link.counters().droppedMalformed, 4U);
    }

    TEST_F(UdpLinkTest, LogsADatagramOfAnotherFormatByItsFormatByte)
    {
        constexpr std::string_view ANOTHER_FORMAT = "its format byte is 8, not 177";
        constexpr std::string_view NOT_CUT = "its blocks do not cut";
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);

        ASSERT_TRUE(sendRaw(link.dataPort(), {0x08, 2, 0, 0, 0, 1}));
        ASSERT_TRUE(sendRaw(link.dataPort(), datagramOf({{7}})));
        ASSERT_TRUE(listener.waitFor(1));

        EXPECT_EQ(countLines(m_sink, ANOTHER_FORMAT), 1U);
        EXPECT_EQ(countLines(m_sink, NOT_CUT), 0U);
        EXPECT_EQ(link.counters().droppedMalformed, 1U);
    }

    TEST_F(UdpLinkTest, StopDropsTheHeldDatagramAndCountsItsBlocks)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);
        RawPeer peer;
        ASSERT_NE(peer.port(), 0);
        EXPECT_EQ(link.send(peer.neighbour(), bytesOf(2)), SendResult::OK);
        EXPECT_EQ(link.send(peer.neighbour(), bytesOf(3)), SendResult::OK);

        link.stop();
        ASSERT_EQ(link.start(listener), StartResult::OK);

        EXPECT_FALSE(peer.receive(QUIET).has_value());
        // Answered OK, then never sent: refused, once.
        EXPECT_EQ(link.flush(), 2U);
        EXPECT_EQ(link.flush(), 0U);
        // A start again sends nothing of before the stop.
        EXPECT_FALSE(peer.receive(QUIET).has_value());
    }

    TEST_F(UdpLinkTest, ADatagramTheSystemRefusesIsCountedAtTheNextFlush)
    {
        UdpLink link{m_diag, m_discoveryPort};
        RecordingListener listener;
        ASSERT_EQ(link.start(listener), StartResult::OK);
        RawPeer peer;
        ASSERT_NE(peer.port(), 0);
        // The system refuses a datagram to the port 0.
        const Neighbour nowhere = UdpLink::NeighbourOf(LOOPBACK, 0);

        EXPECT_EQ(link.send(nowhere, bytesOf(1)), SendResult::OK);
        EXPECT_EQ(link.send(nowhere, bytesOf(2)), SendResult::OK);
        // Sends the two blocks held first, refused, and is answered OK all the same.
        EXPECT_EQ(link.send(peer.neighbour(), bytesOf(3)), SendResult::OK);
        EXPECT_EQ(link.send(nowhere, bytesOf(4)), SendResult::OK);
        EXPECT_EQ(peer.receive(2s), datagramOf({bytesOf(3)}));

        // The two refused in send(), and the one refused at the flush.
        EXPECT_EQ(link.flush(), 3U);
        EXPECT_EQ(link.flush(), 0U);
        // Logged once per run of failures: the datagram to the peer ended the first run.
        EXPECT_EQ(countLines(m_sink, "was not sent"), 2U);
    }

} // namespace
} // namespace quadrille::datalink
