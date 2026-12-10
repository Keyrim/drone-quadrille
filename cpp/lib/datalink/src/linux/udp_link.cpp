#include "datalink/linux/udp_link.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/types/neighbour.hpp"
#include "diag/services/diag_manager.hpp"

#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <system_error>
#include <thread>

namespace quadrille::datalink
{

namespace
{

    /** @brief The longest a receive waits, so that stop() returns */
    constexpr long RECEIVE_TIMEOUT_US = 100'000;

    /** @brief The shortest time between two logs of an oversize datagram, so that a flood of them
     *         does not flood the logs */
    constexpr std::chrono::seconds OVERSIZE_LOG_PERIOD{1};

    /** @brief The pause after a receive failed for another reason than the timeout, so that a
     *         socket that fails at once does not make the thread spin */
    constexpr std::chrono::milliseconds FAILURE_PAUSE{10};

    /** @brief The text of an error number of the OS, from a function that is safe from any thread
     */
    std::string reasonText(int reason)
    {
        return std::error_code{reason, std::generic_category()}.message();
    }

    /** @brief The address of a socket address, as the functions of sockets take it */
    sockaddr *generic(sockaddr_in &address)
    {
        // The interface of the sockets of POSIX is made of this cast.
        return reinterpret_cast<sockaddr *>(&address); // NOLINT(*-pro-type-reinterpret-cast)
    }

    constexpr unsigned PORT_BITS = 16;
    constexpr std::uint64_t PORT_MASK = 0xFFFF;

} // namespace

UdpLink::UdpLink(diag::DiagManager &diag,
                 std::uint16_t localPort,
                 std::optional<Neighbour> broadcastTo)
    : m_logger(diag.createLogger("udp")),
      m_requestedPort(localPort),
      m_broadcastTo(broadcastTo)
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

std::uint16_t UdpLink::localPort() const
{
    const std::scoped_lock guard{m_mutex};
    return m_port;
}

UdpLink::StartResult UdpLink::start(AbsLinkListener &listener)
{
    if (m_thread.joinable())
    {
        return StartResult::OK;
    }
    const int sock = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0)
    {
        m_logger.error() << "no socket: " << reasonText(errno);
        return StartResult::NO_SOCKET;
    }
    const timeval timeout{.tv_sec = 0, .tv_usec = RECEIVE_TIMEOUT_US};
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    address.sin_port = htons(m_requestedPort);
    socklen_t length = sizeof(address);
    // NOLINTNEXTLINE(misc-include-cleaner): SOL_SOCKET and SO_RCVTIMEO come from <sys/socket.h>
    if (::setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) != 0 ||
        ::bind(sock, generic(address), sizeof(address)) != 0 ||
        ::getsockname(sock, generic(address), &length) != 0)
    {
        const int reason = errno;
        ::close(sock);
        m_logger.error() << "the socket of port " << m_requestedPort
                         << " is not ready: " << reasonText(reason);
        return StartResult::NO_SOCKET;
    }
    {
        const std::scoped_lock guard{m_mutex};
        m_socket = sock;
        m_port = ntohs(address.sin_port);
    }
    m_stopping.store(false);
    m_sendFailing.store(false);
    m_droppedOversize.store(0);
    // std::thread throws when the OS cannot make a thread (CPP-5): turned into a failure.
    try
    {
        m_thread = std::thread{[this, sock, &listener] { run(sock, listener); }};
    }
    catch (const std::system_error &)
    {
        {
            const std::scoped_lock guard{m_mutex};
            m_socket = -1;
            m_port = 0;
        }
        ::close(sock);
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
    int sock = -1;
    {
        // A send() in progress holds the mutex: the socket is closed once it is done, and a send()
        // after this sees no socket.
        const std::scoped_lock guard{m_mutex};
        sock = m_socket;
        m_socket = -1;
        m_port = 0;
    }
    ::close(sock);
}

AbsLink::SendResult UdpLink::send(Neighbour to, std::span<const std::uint8_t> frame)
{
    if (frame.size() > BLOCK_SIZE)
    {
        m_logger.error() << "a frame of " << frame.size() << " bytes is longer than a frame";
        return SendResult::FAILED;
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(static_cast<std::uint32_t>(to >> PORT_BITS));
    address.sin_port = htons(static_cast<std::uint16_t>(to & PORT_MASK));

    int reason = 0;
    {
        const std::scoped_lock guard{m_mutex};
        if (m_socket < 0)
        {
            reason = ENOTCONN;
        }
        else if (::sendto(m_socket,
                          frame.data(),
                          frame.size(),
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
        m_logger.warning() << "a frame was not sent: " << reasonText(reason);
    }
    return SendResult::FAILED;
}

AbsLink::SendResult UdpLink::broadcast(std::span<const std::uint8_t> frame)
{
    if (!m_broadcastTo.has_value())
    {
        return SendResult::OK;
    }
    return send(*m_broadcastTo, frame);
}

TransportCounters UdpLink::counters() const
{
    return {.droppedOversize = m_droppedOversize.load()};
}

void UdpLink::run(int socket, AbsLinkListener &listener)
{
    std::array<std::uint8_t, BLOCK_SIZE> buffer{};
    std::optional<std::chrono::steady_clock::time_point> lastOversizeLog;
    bool failing = false;
    while (!m_stopping.load())
    {
        sockaddr_in from{};
        socklen_t fromLength = sizeof(from);
        // MSG_TRUNC: the length returned is the one of the datagram, even when it does not fit.
        const ssize_t received =
            ::recvfrom(socket, buffer.data(), buffer.size(), MSG_TRUNC, generic(from), &fromLength);
        if (received < 0)
        {
            const int reason = errno;
            if (reason == EAGAIN || reason == EWOULDBLOCK || reason == EINTR)
            {
                continue;
            }
            if (!failing)
            {
                failing = true;
                m_logger.warning() << "a datagram was not received: " << reasonText(reason);
            }
            std::this_thread::sleep_for(FAILURE_PAUSE);
            continue;
        }
        failing = false;
        const auto size = static_cast<std::size_t>(received);
        if (size > BLOCK_SIZE)
        {
            m_droppedOversize.fetch_add(1);
            const auto now = std::chrono::steady_clock::now();
            if (!lastOversizeLog.has_value() || now - *lastOversizeLog >= OVERSIZE_LOG_PERIOD)
            {
                lastOversizeLog = now;
                m_logger.warning() << "a datagram of " << size << " bytes is dropped: longer than "
                                   << "a frame";
            }
            continue;
        }
        listener.onFrame(NeighbourOf(ntohl(from.sin_addr.s_addr), ntohs(from.sin_port)),
                         std::span<const std::uint8_t>{buffer.data(), size});
    }
}

} // namespace quadrille::datalink
