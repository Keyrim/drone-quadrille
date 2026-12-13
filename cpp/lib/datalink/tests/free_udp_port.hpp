#pragma once

#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstdint>

namespace quadrille::datalink
{

/**
 * @brief Get a UDP port that no socket of the machine holds now: a socket is bound to the port 0
 *        of every address, its port read, then it is closed
 * @note For a test whose links must not meet those of another test run at once, nor a program
 *       of the laptop: each takes a port of the discovery of its own, and binds it at once.
 * @return The port, in host order; 0 when the system gave none
 */
inline std::uint16_t freeUdpPort()
{
    const int sock = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0)
    {
        return 0;
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    address.sin_port = 0;
    socklen_t length = sizeof(address);
    // The interface of the sockets of POSIX is made of this cast.
    auto *generic = reinterpret_cast<sockaddr *>(&address); // NOLINT(*-pro-type-reinterpret-cast)
    const bool bound =
        ::bind(sock, generic, sizeof(address)) == 0 && ::getsockname(sock, generic, &length) == 0;
    ::close(sock);
    return bound ? ntohs(address.sin_port) : 0;
}

} // namespace quadrille::datalink
