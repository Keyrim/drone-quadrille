#include "sim/services/udp_step_transport.hpp"

#include "sim/services/abs_step_transport.hpp"
#include "sim/services/step_channel.hpp"

#include <netinet/in.h>
#include <sys/poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdint>
#include <memory>

namespace quadrille::sim
{

namespace
{

    /** @brief The longest connect() waits for the answer to its knock */
    constexpr std::chrono::milliseconds KNOCK_TIMEOUT{200};

    /** @brief The byte of a knock, whatever its value: only its length counts */
    constexpr std::uint8_t KNOCK = 1;

    /** @brief A socket address of 127.0.0.1, its port in host order */
    sockaddr_in loopback(std::uint16_t port)
    {
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(port);
        return address;
    }

    /** @brief The address of a socket address, as the functions of sockets take it */
    sockaddr *generic(sockaddr_in &address)
    {
        // The interface of the sockets of POSIX is made of this cast.
        return reinterpret_cast<sockaddr *>(&address); // NOLINT(*-pro-type-reinterpret-cast)
    }

    /**
     * @brief Open a socket of UDP bound to a port of 127.0.0.1
     * @param port The port to bind, 0 for one the system picks; set to the port bound
     * @param reason Set to the error number when it fails
     * @return The socket, or -1 when it fails
     */
    int openSocket(std::uint16_t &port, int &reason)
    {
        const int sock = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
        if (sock < 0)
        {
            reason = errno;
            return -1;
        }
        sockaddr_in address = loopback(port);
        socklen_t length = sizeof(address);
        if (::bind(sock, generic(address), sizeof(address)) != 0 ||
            ::getsockname(sock, generic(address), &length) != 0)
        {
            reason = errno;
            ::close(sock);
            return -1;
        }
        port = ntohs(address.sin_port);
        return sock;
    }

    /** @brief Set the peer of a socket of UDP to a port of 127.0.0.1 */
    bool connectTo(int sock, std::uint16_t port)
    {
        sockaddr_in address = loopback(port);
        return ::connect(sock, generic(address), sizeof(address)) == 0;
    }

    /**
     * @brief Knock at a port and read the answer of its listener
     * @param sock A socket connected to the port
     * @param answer Set to the port of the answer
     * @return OK when the listener answered
     */
    AbsStepTransport::ConnectResult knock(int sock, std::uint16_t &answer)
    {
        using Result = AbsStepTransport::ConnectResult;
        if (::send(sock, &KNOCK, sizeof(KNOCK), MSG_NOSIGNAL) < 0)
        {
            return errno == ECONNREFUSED ? Result::NO_GAZEBO : Result::FAILED;
        }
        const auto limit = std::chrono::steady_clock::now() + KNOCK_TIMEOUT;
        while (true)
        {
            const auto left = std::chrono::ceil<std::chrono::milliseconds>(
                limit - std::chrono::steady_clock::now());
            if (left <= std::chrono::milliseconds::zero())
            {
                return Result::NO_GAZEBO;
            }
            pollfd waited{.fd = sock, .events = POLLIN, .revents = 0};
            const int ready = ::poll(&waited, 1, static_cast<int>(left.count()));
            if (ready < 0 && errno != EINTR)
            {
                return Result::FAILED;
            }
            if (ready <= 0)
            {
                continue;
            }
            const ssize_t received =
                ::recv(sock, &answer, sizeof(answer), MSG_TRUNC | MSG_DONTWAIT);
            if (received == sizeof(answer))
            {
                return Result::OK;
            }
            // Refused: no socket at the port. Another length: not the answer of a listener.
            if (received >= 0 || errno == ECONNREFUSED)
            {
                return Result::NO_GAZEBO;
            }
            if (errno != EINTR && errno != EAGAIN)
            {
                return Result::FAILED;
            }
        }
    }

} // namespace

UdpStepTransport::UdpStepTransport(std::uint16_t port)
    : m_port(port)
{
}

UdpStepTransport::~UdpStepTransport()
{
    if (m_listener >= 0)
    {
        ::close(m_listener);
    }
}

std::uint16_t UdpStepTransport::port() const
{
    return m_port;
}

AbsStepTransport::ListenResult UdpStepTransport::listen()
{
    if (m_listener >= 0)
    {
        return ListenResult::OK;
    }
    int reason = 0;
    const int sock = openSocket(m_port, reason);
    if (sock < 0)
    {
        return reason == EADDRINUSE ? ListenResult::TAKEN : ListenResult::FAILED;
    }
    m_listener = sock;
    return ListenResult::OK;
}

std::unique_ptr<StepChannel> UdpStepTransport::accept()
{
    if (m_listener < 0)
    {
        return nullptr;
    }
    std::uint8_t byte = 0;
    sockaddr_in drone{};
    socklen_t length = sizeof(drone);
    const ssize_t received = ::recvfrom(m_listener,
                                        &byte,
                                        sizeof(byte),
                                        MSG_TRUNC | MSG_DONTWAIT,
                                        generic(drone),
                                        &length);
    if (received != sizeof(byte))
    {
        return nullptr;
    }
    std::uint16_t port = 0;
    int reason = 0;
    const int sock = openSocket(port, reason);
    if (sock < 0)
    {
        return nullptr;
    }
    // The answer leaves from the listener: the drone hears no other socket yet.
    if (::connect(sock, generic(drone), sizeof(drone)) != 0 || ::sendto(m_listener,
                                                                        &port,
                                                                        sizeof(port),
                                                                        MSG_NOSIGNAL | MSG_DONTWAIT,
                                                                        generic(drone),
                                                                        sizeof(drone)) < 0)
    {
        ::close(sock);
        return nullptr;
    }
    return std::make_unique<StepChannel>(sock);
}

AbsStepTransport::ConnectResult UdpStepTransport::connect(std::unique_ptr<StepChannel> &channel)
{
    if (m_port == 0)
    {
        return ConnectResult::NO_GAZEBO;
    }
    std::uint16_t own = 0;
    int reason = 0;
    const int sock = openSocket(own, reason);
    if (sock < 0)
    {
        return ConnectResult::FAILED;
    }
    std::uint16_t answer = 0;
    ConnectResult result = connectTo(sock, m_port) ? knock(sock, answer) : ConnectResult::FAILED;
    if (result == ConnectResult::OK && !connectTo(sock, answer))
    {
        result = ConnectResult::FAILED;
    }
    if (result != ConnectResult::OK)
    {
        ::close(sock);
        return result;
    }
    channel = std::make_unique<StepChannel>(sock);
    return ConnectResult::OK;
}

} // namespace quadrille::sim
