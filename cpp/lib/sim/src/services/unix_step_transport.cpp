#include "sim/services/unix_step_transport.hpp"

#include "sim/services/abs_step_transport.hpp"
#include "sim/services/step_channel.hpp"

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstddef>
#include <memory>
#include <span>
#include <string>
#include <utility>

namespace quadrille::sim
{

namespace
{

    /** @brief The drones that can wait for accept() */
    constexpr int BACKLOG = 8;

    /** @brief The address of a name of the abstract namespace */
    struct Address
    {
        sockaddr_un bytes{};
        socklen_t length{0}; ///< Exact: each byte within it is part of the name
    };

    /**
     * @brief Make the address of a name
     * @param name The name
     * @param address Set to its address
     * @return true when the name fits in an address
     */
    bool fits(const std::string &name, Address &address)
    {
        const std::span path{address.bytes.sun_path};
        // The first byte, left at 0, says the abstract namespace.
        if (name.size() >= path.size())
        {
            return false;
        }
        address.bytes.sun_family = AF_UNIX;
        std::ranges::copy(name, path.begin() + 1);
        address.length = static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + 1 + name.size());
        return true;
    }

    /** @brief The address of a socket address, as the functions of sockets take it */
    const sockaddr *generic(const sockaddr_un &address)
    {
        // The interface of the sockets of POSIX is made of this cast.
        return reinterpret_cast<const sockaddr *>(&address); // NOLINT(*-pro-type-reinterpret-cast)
    }

    /** @brief Open a socket of the link, whose connect() and accept() do not wait */
    int openSocket()
    {
        return ::socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    }

} // namespace

UnixStepTransport::UnixStepTransport(std::string name)
    : m_name(std::move(name))
{
}

UnixStepTransport::~UnixStepTransport()
{
    if (m_listener >= 0)
    {
        ::close(m_listener);
    }
}

AbsStepTransport::ListenResult UnixStepTransport::listen()
{
    if (m_listener >= 0)
    {
        return ListenResult::OK;
    }
    Address address;
    if (!fits(m_name, address))
    {
        errno = ENAMETOOLONG;
        return ListenResult::FAILED;
    }
    const int sock = openSocket();
    if (sock < 0)
    {
        return ListenResult::FAILED;
    }
    if (::bind(sock, generic(address.bytes), address.length) != 0 || ::listen(sock, BACKLOG) != 0)
    {
        const int reason = errno;
        ::close(sock);
        errno = reason;
        return reason == EADDRINUSE ? ListenResult::TAKEN : ListenResult::FAILED;
    }
    m_listener = sock;
    return ListenResult::OK;
}

std::unique_ptr<StepChannel> UnixStepTransport::accept()
{
    if (m_listener < 0)
    {
        return nullptr;
    }
    const int sock = ::accept4(m_listener, nullptr, nullptr, SOCK_CLOEXEC);
    if (sock < 0)
    {
        return nullptr;
    }
    return std::make_unique<StepChannel>(sock);
}

AbsStepTransport::ConnectResult UnixStepTransport::connect(std::unique_ptr<StepChannel> &channel)
{
    Address address;
    if (!fits(m_name, address))
    {
        return ConnectResult::FAILED;
    }
    const int sock = openSocket();
    if (sock < 0)
    {
        return ConnectResult::FAILED;
    }
    if (::connect(sock, generic(address.bytes), address.length) != 0)
    {
        const int reason = errno;
        ::close(sock);
        // EAGAIN: the listener takes no more drones.
        return reason == ECONNREFUSED || reason == EAGAIN ? ConnectResult::NO_GAZEBO
                                                          : ConnectResult::FAILED;
    }
    channel = std::make_unique<StepChannel>(sock);
    return ConnectResult::OK;
}

} // namespace quadrille::sim
