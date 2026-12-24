#include "sim/services/step_channel.hpp"

#include <sys/poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstddef>
#include <ctime>
#include <span>

namespace quadrille::sim
{

namespace
{

    /** @brief Tell whether an error number of a socket says that the other end is gone */
    bool saysGone(int reason)
    {
        // ECONNREFUSED: UDP, no socket at the other port any more.
        return reason == ECONNRESET || reason == ECONNREFUSED || reason == EPIPE;
    }

} // namespace

StepChannel::StepChannel(int socket)
    : m_socket(socket)
{
}

StepChannel::~StepChannel()
{
    // Nothing to do when it does not leave: the other end is gone, or sees it at its limit.
    static_cast<void>(sendBytes({}));
    ::close(m_socket);
}

StepChannel::SendResult StepChannel::sendBytes(std::span<const std::byte> message)
{
    while (::send(m_socket, message.data(), message.size(), MSG_NOSIGNAL | MSG_DONTWAIT) < 0)
    {
        const int reason = errno;
        if (saysGone(reason))
        {
            m_gone = true;
            return SendResult::CLOSED;
        }
        if (reason != EINTR)
        {
            return SendResult::FAILED;
        }
    }
    return SendResult::OK;
}

StepChannel::ReceiveResult StepChannel::receiveBytes(std::span<std::byte> message,
                                                     std::chrono::nanoseconds timeout)
{
    const auto start = std::chrono::steady_clock::now();
    while (true)
    {
        // MSG_TRUNC: the length returned is the one of the message, even when it does not fit.
        const ssize_t received =
            ::recv(m_socket, message.data(), message.size(), MSG_TRUNC | MSG_DONTWAIT);
        if (received == 0)
        {
            // UDP has this one empty message only: what follows it is kept here.
            m_gone = true;
            return ReceiveResult::CLOSED;
        }
        if (received > 0)
        {
            return static_cast<std::size_t>(received) == message.size() ? ReceiveResult::OK
                                                                        : ReceiveResult::FAILED;
        }
        const int reason = errno;
        if (saysGone(reason))
        {
            // The socket tells it before the messages that still wait: they are read first.
            m_gone = true;
            continue;
        }
        if (reason == EINTR)
        {
            continue;
        }
        if (reason != EAGAIN)
        {
            return ReceiveResult::FAILED;
        }
        if (m_gone)
        {
            return ReceiveResult::CLOSED;
        }
        const std::chrono::nanoseconds left = timeout - (std::chrono::steady_clock::now() - start);
        if (left <= std::chrono::nanoseconds::zero())
        {
            return ReceiveResult::TIMEOUT;
        }
        const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(left);
        const timespec limit{.tv_sec = seconds.count(), .tv_nsec = (left - seconds).count()};
        pollfd waited{.fd = m_socket, .events = POLLIN, .revents = 0};
        if (::ppoll(&waited, 1, &limit, nullptr) < 0 && errno != EINTR)
        {
            return ReceiveResult::FAILED;
        }
    }
}

} // namespace quadrille::sim
