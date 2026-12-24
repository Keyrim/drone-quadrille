#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

namespace quadrille::sim
{

/**
 * @brief One connected socket of the link of a step, that carries one message at a time
 *
 * The socket keeps the bounds of the messages: a SOCK_SEQPACKET socket, or a connected socket of
 * UDP. An empty message says that the link ends.
 */
class StepChannel final
{
  public:
    /** @brief What became of a message to send */
    enum class SendResult : std::uint8_t
    {
        OK,     ///< The message left
        CLOSED, ///< The other end is gone
        FAILED  ///< The socket refused the message, its queue full included
    };

    /** @brief What a wait for a message gave */
    enum class ReceiveResult : std::uint8_t
    {
        OK,      ///< A message is read
        TIMEOUT, ///< None came in time
        CLOSED,  ///< The other end is gone, and nothing of it waits
        FAILED   ///< The socket failed, or the message has another size
    };

    /**
     * @brief Take a connected socket
     * @param socket The descriptor of the socket, closed by the channel
     */
    explicit StepChannel(int socket);

    /** @brief Send an empty message, which says that the link ends, and close the socket */
    ~StepChannel();

    StepChannel(const StepChannel &) = delete;
    StepChannel &operator=(const StepChannel &) = delete;
    StepChannel(StepChannel &&) = delete;
    StepChannel &operator=(StepChannel &&) = delete;

    /**
     * @brief Send a message as its bytes, without waiting
     * @param message The message
     * @return OK when it left
     */
    template <typename TMessage>
    [[nodiscard]] SendResult send(const TMessage &message)
    {
        static_assert(std::is_trivially_copyable_v<TMessage>);
        return sendBytes(std::as_bytes(std::span{&message, 1}));
    }

    /**
     * @brief Read the next message, waiting for it at most for a time
     * @param message Set to the message when the result is OK; not to be read otherwise
     * @param timeout The longest to wait; 0 does not wait
     * @return OK when a message is read
     */
    template <typename TMessage>
    [[nodiscard]] ReceiveResult receive(TMessage &message, std::chrono::nanoseconds timeout)
    {
        static_assert(std::is_trivially_copyable_v<TMessage>);
        return receiveBytes(std::as_writable_bytes(std::span{&message, 1}), timeout);
    }

  private:
    /** @brief send() of the bytes of a message */
    [[nodiscard]] SendResult sendBytes(std::span<const std::byte> message);

    /** @brief receive() into the bytes of a message */
    [[nodiscard]] ReceiveResult receiveBytes(std::span<std::byte> message,
                                             std::chrono::nanoseconds timeout);

    const int m_socket;
    bool m_gone{false}; ///< The socket or an empty message told that the other end is gone
};

} // namespace quadrille::sim
