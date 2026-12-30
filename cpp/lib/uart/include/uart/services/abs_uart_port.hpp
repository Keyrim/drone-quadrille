#pragma once

#include "uart/models/uart_counters.hpp"
#include "uart/services/abs_uart_listener.hpp"
#include "uart/utilities/ring_read.hpp"

#include <cstdint>
#include <span>

namespace quadrille::uart
{

/** @brief A USART with its receive ring filled by a DMA and its send ring, and no task */
class AbsUartPort
{
  public:
    /** @brief The outcome of start() */
    enum class StartResult : std::uint8_t
    {
        OK,
        BUSY ///< Its USART is started already
    };

    /** @brief The outcome of send() */
    enum class SendResult : std::uint8_t
    {
        OK,
        FAILED ///< Not started, no send ring, or no room
    };

    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsUartPort() = default;

    /**
     * @brief Starts the USART: the bytes received fill the receive ring
     * @param listener Told from an interrupt when bytes came; it must outlive the port
     * @return OK, or BUSY if the USART is started already
     */
    [[nodiscard]] virtual StartResult start(AbsUartListener &listener) = 0;

    /** @brief Stops the USART; the bytes not sent are dropped */
    virtual void stop() = 0;

    /**
     * @brief Takes the bytes received since the last call, in place in the ring
     * @note Called in the task of the user. Read the bytes before the DMA laps them.
     * @return The bytes in order, in two pieces when they wrap
     */
    [[nodiscard]] virtual ring::Pieces takeReceived() = 0;

    /**
     * @brief Queues bytes to send, all or none
     * @param bytes The bytes to send
     * @return OK if they are all queued, FAILED otherwise
     */
    [[nodiscard]] virtual SendResult send(std::span<const std::uint8_t> bytes) = 0;

    /**
     * @brief Queues bytes to send, all or none, without copying the long part of them
     * @param head The bytes that go first, copied; may be empty
     * @param run The bytes that follow, left in place, not empty: they must stay where they are
     *            until they are sent. Written meanwhile, they are sent as they then are.
     * @return OK if they are all queued, FAILED otherwise
     */
    [[nodiscard]] virtual SendResult sendInPlace(std::span<const std::uint8_t> head,
                                                 std::span<const std::uint8_t> run) = 0;

    /** @brief Tells what the line counted since the start */
    [[nodiscard]] virtual UartCounters counters() const = 0;
};

} // namespace quadrille::uart
