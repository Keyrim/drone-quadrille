#include "datalink/linux/udp_link.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/types/neighbour.hpp"
#include "diag/services/diag_manager.hpp"

#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <sys/poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <span>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

namespace quadrille::datalink
{

namespace
{

    /** @brief The longest the thread waits for a datagram, so that stop() returns */
    constexpr int POLL_TIMEOUT_MS = 100;

    /** @brief The shortest time between two logs of an oversize datagram, so that a flood of them
     *         does not flood the logs */
    constexpr std::chrono::seconds OVERSIZE_LOG_PERIOD{1};

    /** @brief The pause after a receive failed for another reason than no datagram, so that a
     *         socket that fails at once does not make the thread spin */
    constexpr std::chrono::milliseconds FAILURE_PAUSE{10};

    /** @brief The broadcast address of the loopback, which no interface lists as one: the links
     *         of the laptop hear each other by it, whatever its other interfaces */
    constexpr std::uint32_t LOOPBACK_BROADCAST = 0x7FFFFFFF;

    constexpr unsigned PORT_BITS = 16;
    constexpr std::uint64_t PORT_MASK = 0xFFFF;

    /** @brief The text of an error number of the OS, from a function that is safe from any thread
     */
    std::string reasonText(int reason)
    {
        return std::error_code{reason, std::generic_category()}.message();
    }

    constexpr unsigned BITS_PER_OCTET = 8;
    constexpr std::uint32_t OCTET_MASK = 0xFF;

    /** @brief An IPv4 address in host order, as text: 192.168.1.31 */
    std::string ipv4Text(std::uint32_t ipv4)
    {
        std::string text;
        for (unsigned shift = 3 * BITS_PER_OCTET;; shift -= BITS_PER_OCTET)
        {
            text += std::to_string((ipv4 >> shift) & OCTET_MASK);
            if (shift == 0)
            {
                return text;
            }
            text += '.';
        }
    }

    /** @brief The address of a socket address, as the functions of sockets take it */
    sockaddr *generic(sockaddr_in &address)
    {
        // The interface of the sockets of POSIX is made of this cast.
        return reinterpret_cast<sockaddr *>(&address); // NOLINT(*-pro-type-reinterpret-cast)
    }

    /** @brief The IPv4 address of an entry of getifaddrs(), in host order */
    std::uint32_t ipv4Of(const sockaddr *address)
    {
        // The interface of getifaddrs() is made of this cast: the family says the type.
        // NOLINTNEXTLINE(*-pro-type-reinterpret-cast)
        return ntohl(reinterpret_cast<const sockaddr_in *>(address)->sin_addr.s_addr);
    }

    /** @brief A socket address of IPv4, an address and a port in host order */
    sockaddr_in socketAddress(std::uint32_t ipv4, std::uint16_t port)
    {
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(ipv4);
        address.sin_port = htons(port);
        return address;
    }

    /**
     * @brief Open a socket of UDP, with an option on, bound to a port of every address
     * @param option SO_REUSEADDR or SO_BROADCAST, set to 1 before the bind
     * @param port The port to bind, 0 for one the system picks; set to the port bound
     * @param reason Set to the error number when it fails
     * @return The socket, or -1 when it fails
     */
    int openSocket(int option, std::uint16_t &port, int &reason)
    {
        const int sock = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (sock < 0)
        {
            reason = errno;
            return -1;
        }
        const int on = 1;
        sockaddr_in address = socketAddress(INADDR_ANY, port);
        socklen_t length = sizeof(address);
        // NOLINTNEXTLINE(misc-include-cleaner): SOL_SOCKET comes from <sys/socket.h>
        if (::setsockopt(sock, SOL_SOCKET, option, &on, sizeof(on)) != 0 ||
            ::bind(sock, generic(address), sizeof(address)) != 0 ||
            ::getsockname(sock, generic(address), &length) != 0)
        {
            reason = errno;
            ::close(sock);
            return -1;
        }
        port = ntohs(address.sin_port);
        return sock;
    }

} // namespace

UdpLink::UdpLink(diag::DiagManager &diag, std::uint16_t discoveryPort)
    : m_logger(diag.createLogger("udp")),
      m_discoveryPort(discoveryPort)
{
}

UdpLink::~UdpLink()
{
    // This class's own stop(): no class derives from it.
    UdpLink::stop();
}

Neighbour UdpLink::NeighbourOf(std::uint32_t ipv4, std::uint16_t port)
{
    return (static_cast<Neighbour>(ipv4) << PORT_BITS) | port;
}

std::uint16_t UdpLink::dataPort() const
{
    const std::scoped_lock guard{m_mutex};
    return m_dataPort;
}

UdpLink::StartResult UdpLink::start(AbsLinkListener &listener)
{
    if (m_thread.joinable())
    {
        return StartResult::OK;
    }
    // The discovery first: a socket of the data bound before could take its port, which the
    // system no longer gives once it is held.
    int reason = 0;
    std::uint16_t discoveryPort = m_discoveryPort;
    // NOLINTNEXTLINE(misc-include-cleaner): SO_REUSEADDR comes from <sys/socket.h>
    const int discovery = openSocket(SO_REUSEADDR, discoveryPort, reason);
    if (discovery < 0)
    {
        m_logger.error() << "the socket of the discovery, port " << m_discoveryPort
                         << ", is not ready: " << reasonText(reason);
        return StartResult::NO_SOCKET;
    }
    std::uint16_t port = 0;
    // NOLINTNEXTLINE(misc-include-cleaner): SO_BROADCAST comes from <sys/socket.h>
    const int data = openSocket(SO_BROADCAST, port, reason);
    if (data < 0)
    {
        ::close(discovery);
        m_logger.error() << "the socket of the data is not ready: " << reasonText(reason);
        return StartResult::NO_SOCKET;
    }
    // The addresses of the laptop, before the first datagram comes.
    readInterfaces();
    {
        const std::scoped_lock guard{m_mutex};
        m_discoverySocket = discovery;
        m_dataSocket = data;
        m_dataPort = port;
        m_failingBroadcasts.clear();
    }
    m_stopping.store(false);
    m_sendFailing.store(false);
    m_discoveryRefusing.store(false);
    m_broadcastFailing.store(false);
    m_droppedOversize.store(0);
    m_receiveFailing = false;
    m_lastOversizeLog.reset();
    m_lastAddressesRead.reset();
    // std::thread throws when the OS cannot make a thread (CPP-5): turned into a failure.
    try
    {
        m_thread =
            std::thread{[this, discovery, data, &listener] { run(discovery, data, listener); }};
    }
    catch (const std::system_error &)
    {
        {
            const std::scoped_lock guard{m_mutex};
            m_discoverySocket = -1;
            m_dataSocket = -1;
            m_dataPort = 0;
        }
        ::close(discovery);
        ::close(data);
        m_logger.error() << "the thread that receives did not start";
        return StartResult::NO_CONTEXT;
    }
    return StartResult::OK;
}

void UdpLink::stop()
{
    if (!m_thread.joinable())
    {
        return;
    }
    m_stopping.store(true);
    m_thread.join();
    int discovery = -1;
    int data = -1;
    {
        // A send in progress holds the mutex: the sockets are closed once it is done, and a send
        // after this sees none.
        const std::scoped_lock guard{m_mutex};
        discovery = m_discoverySocket;
        data = m_dataSocket;
        m_discoverySocket = -1;
        m_dataSocket = -1;
        m_dataPort = 0;
    }
    ::close(discovery);
    ::close(data);
}

AbsLink::SendResult UdpLink::send(Neighbour to, std::span<const std::uint8_t> block)
{
    if (block.size() > BLOCK_SIZE)
    {
        m_logger.error() << "a block of " << block.size() << " bytes is longer than a block";
        return SendResult::FAILED;
    }
    const auto port = static_cast<std::uint16_t>(to & PORT_MASK);
    if (port == m_discoveryPort)
    {
        // In unicast, one socket of the machine only would get it, not each link of the machine.
        if (!m_discoveryRefusing.exchange(true))
        {
            m_logger.warning() << "a block to the port of the discovery, " << port
                               << ", is refused";
        }
        return SendResult::FAILED;
    }
    m_discoveryRefusing.store(false);
    sockaddr_in address = socketAddress(static_cast<std::uint32_t>(to >> PORT_BITS), port);
    int reason = 0;
    {
        const std::scoped_lock guard{m_mutex};
        if (m_dataSocket < 0)
        {
            reason = ENOTCONN;
        }
        else if (::sendto(m_dataSocket,
                          block.data(),
                          block.size(),
                          MSG_DONTWAIT,
                          generic(address),
                          sizeof(address)) < 0)
        {
            reason = errno;
        }
    }
    // Logged with the mutex released: a log may come back into send().
    if (reason == 0)
    {
        m_sendFailing.store(false);
        return SendResult::OK;
    }
    if (!m_sendFailing.exchange(true))
    {
        m_logger.warning() << "a block was not sent: " << reasonText(reason);
    }
    return SendResult::FAILED;
}

AbsLink::SendResult UdpLink::broadcast(std::span<const std::uint8_t> block)
{
    if (block.size() > BLOCK_SIZE)
    {
        m_logger.error() << "a broadcast of " << block.size() << " bytes is longer than a block";
        return SendResult::FAILED;
    }
    bool started = false;
    bool sent = false;
    std::vector<BroadcastFailure> failures;
    std::vector<BroadcastFailure> newFailures;
    {
        const std::scoped_lock guard{m_mutex};
        started = m_dataSocket >= 0;
        if (started)
        {
            // The interfaces are read only while the link runs, as they change.
            std::vector<std::uint32_t> broadcasts = readInterfaces();
            broadcasts.push_back(LOOPBACK_BROADCAST);
            for (const std::uint32_t to : broadcasts)
            {
                sockaddr_in address = socketAddress(to, m_discoveryPort);
                if (::sendto(m_dataSocket,
                             block.data(),
                             block.size(),
                             MSG_DONTWAIT,
                             generic(address),
                             sizeof(address)) < 0)
                {
                    failures.push_back({.address = to, .reason = errno});
                }
                else
                {
                    sent = true;
                }
            }
            newFailures = newBroadcastFailures(failures);
        }
    }
    // Logged with the mutex released: a log may come back into the link.
    if (!started)
    {
        if (!m_broadcastFailing.exchange(true))
        {
            m_logger.warning() << "a broadcast was not sent: " << reasonText(ENOTCONN);
        }
        return SendResult::FAILED;
    }
    m_broadcastFailing.store(false);
    for (const BroadcastFailure &failure : newFailures)
    {
        m_logger.warning() << "a broadcast to " << ipv4Text(failure.address)
                           << " was not sent: " << reasonText(failure.reason);
    }
    return sent ? SendResult::OK : SendResult::FAILED;
}

std::vector<UdpLink::BroadcastFailure> UdpLink::newBroadcastFailures(
    const std::vector<BroadcastFailure> &failures)
{
    std::vector<BroadcastFailure> newFailures;
    for (const BroadcastFailure &failure : failures)
    {
        if (std::ranges::find(m_failingBroadcasts, failure.address) == m_failingBroadcasts.end())
        {
            newFailures.push_back(failure);
        }
    }
    // An address that took this one, or is no longer read, starts its next run of failures.
    m_failingBroadcasts.clear();
    for (const BroadcastFailure &failure : failures)
    {
        m_failingBroadcasts.push_back(failure.address);
    }
    return newFailures;
}

std::size_t UdpLink::flush()
{
    return 0;
}

TransportCounters UdpLink::counters() const
{
    return {.droppedOversize = m_droppedOversize.load()};
}

void UdpLink::run(int discoverySocket, int dataSocket, AbsLinkListener &listener)
{
    std::array<std::uint8_t, BLOCK_SIZE> buffer{};
    std::array<pollfd, 2> sockets{{
        {.fd = discoverySocket, .events = POLLIN, .revents = 0},
        {.fd = dataSocket, .events = POLLIN, .revents = 0},
    }};
    while (!m_stopping.load())
    {
        const int ready = ::poll(sockets.data(), sockets.size(), POLL_TIMEOUT_MS);
        if (ready < 0 && errno != EINTR)
        {
            const int reason = errno;
            if (!m_receiveFailing)
            {
                m_receiveFailing = true;
                m_logger.warning() << "the sockets were not polled: " << reasonText(reason);
            }
            std::this_thread::sleep_for(FAILURE_PAUSE);
        }
        if (ready <= 0)
        {
            // Nothing came, a signal, or a failure: the loop checks m_stopping again.
            continue;
        }
        for (const pollfd &socket : sockets)
        {
            if (socket.revents != 0)
            {
                receive(socket.fd, buffer, listener);
            }
        }
    }
}

void UdpLink::receive(int socket, std::span<std::uint8_t> buffer, AbsLinkListener &listener)
{
    sockaddr_in from{};
    socklen_t fromLength = sizeof(from);
    // MSG_TRUNC: the length returned is the one of the datagram, even when it does not fit.
    const ssize_t received = ::recvfrom(socket,
                                        buffer.data(),
                                        buffer.size(),
                                        MSG_TRUNC | MSG_DONTWAIT,
                                        generic(from),
                                        &fromLength);
    if (received < 0)
    {
        const int reason = errno;
        if (reason == EAGAIN || reason == EWOULDBLOCK || reason == EINTR)
        {
            return;
        }
        if (!m_receiveFailing)
        {
            m_receiveFailing = true;
            m_logger.warning() << "a datagram was not received: " << reasonText(reason);
        }
        std::this_thread::sleep_for(FAILURE_PAUSE);
        return;
    }
    m_receiveFailing = false;
    const auto size = static_cast<std::size_t>(received);
    if (size > buffer.size())
    {
        m_droppedOversize.fetch_add(1);
        const auto now = std::chrono::steady_clock::now();
        if (!m_lastOversizeLog.has_value() || now - *m_lastOversizeLog >= OVERSIZE_LOG_PERIOD)
        {
            m_lastOversizeLog = now;
            m_logger.warning() << "a datagram of " << size
                               << " bytes is dropped: longer than a block";
        }
        return;
    }
    listener.onFrame(NeighbourOf(nameOf(ntohl(from.sin_addr.s_addr)), ntohs(from.sin_port)),
                     buffer.first(size));
}

std::uint32_t UdpLink::nameOf(std::uint32_t ipv4)
{
    if (isOfTheLaptop(ipv4))
    {
        return INADDR_LOOPBACK;
    }
    // Not known: an address of another machine, or one the laptop took since its interfaces were
    // last read.
    const auto now = std::chrono::steady_clock::now();
    if (m_lastAddressesRead.has_value() && now - *m_lastAddressesRead < ADDRESSES_READ_PERIOD)
    {
        return ipv4;
    }
    m_lastAddressesRead = now;
    readInterfaces();
    return isOfTheLaptop(ipv4) ? INADDR_LOOPBACK : ipv4;
}

std::vector<std::uint32_t> UdpLink::readInterfaces()
{
    std::vector<std::uint32_t> broadcasts;
    ifaddrs *first = nullptr;
    if (::getifaddrs(&first) != 0)
    {
        // The addresses kept stay as they were.
        return broadcasts;
    }
    std::vector<std::uint32_t> addresses;
    for (const ifaddrs *entry = first; entry != nullptr; entry = entry->ifa_next)
    {
        if (entry->ifa_addr == nullptr || entry->ifa_addr->sa_family != AF_INET)
        {
            continue;
        }
        addresses.push_back(ipv4Of(entry->ifa_addr));
        const bool up = (entry->ifa_flags & IFF_UP) != 0U;
        const bool broadcasting = (entry->ifa_flags & IFF_BROADCAST) != 0U;
        // ifa_broadaddr is the broadcast address only for an interface with IFF_BROADCAST.
        if (up && broadcasting && entry->ifa_broadaddr != nullptr)
        {
            broadcasts.push_back(ipv4Of(entry->ifa_broadaddr));
        }
    }
    ::freeifaddrs(first);
    {
        const std::scoped_lock guard{m_addressesMutex};
        m_addresses = std::move(addresses);
    }
    return broadcasts;
}

bool UdpLink::isOfTheLaptop(std::uint32_t ipv4)
{
    const std::scoped_lock guard{m_addressesMutex};
    return std::ranges::find(m_addresses, ipv4) != m_addresses.end();
}

} // namespace quadrille::datalink
