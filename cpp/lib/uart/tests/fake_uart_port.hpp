#pragma once

#include "uart/models/uart_counters.hpp"
#include "uart/services/abs_uart_listener.hpp"
#include "uart/services/abs_uart_port.hpp"
#include "uart/utilities/ring_read.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace quadrille::uart
{

/**
 * @brief A port for the tests: the test writes the bytes into the ring as a DMA would, and says
 *        when the interrupt comes
 */
class FakeUartPort final : public AbsUartPort
{
  public:
    /**
     * @brief Makes a port over the ring the test gives
     * @param ring The receive ring; it must outlive the port
     */
    explicit FakeUartPort(std::span<std::uint8_t> ring)
        : m_ring(ring)
    {
    }

    [[nodiscard]] StartResult start(AbsUartListener &listener) override
    {
        if (startResult == StartResult::OK)
        {
            m_listener = &listener;
            m_started = true;
        }
        return startResult;
    }

    void stop() override
    {
        m_started = false;
        m_listener = nullptr;
    }

    [[nodiscard]] ring::Pieces takeReceived() override
    {
        const ring::Pieces pieces = ring::received(m_ring, m_readPosition, m_writePosition);
        m_readPosition = m_writePosition;
        return pieces;
    }

    [[nodiscard]] SendResult send(std::span<const std::uint8_t> bytes) override
    {
        if (!m_started)
        {
            return SendResult::FAILED;
        }
        sent.insert(sent.end(), bytes.begin(), bytes.end());
        return SendResult::OK;
    }

    [[nodiscard]] SendResult sendInPlace(std::span<const std::uint8_t> head,
                                         std::span<const std::uint8_t> run) override
    {
        return send(head) == SendResult::OK ? send(run) : SendResult::FAILED;
    }

    [[nodiscard]] UartCounters counters() const override
    {
        return counts;
    }

    /** @brief Writes bytes at the position of the DMA, and wraps at the end of the ring */
    void receive(std::span<const std::uint8_t> bytes)
    {
        for (const std::uint8_t byte : bytes)
        {
            m_ring[m_writePosition] = byte;
            m_writePosition = (m_writePosition + 1) % m_ring.size();
        }
    }

    /** @brief Calls onReceivedFromInterrupt() of the listener, if started */
    void signal()
    {
        if (m_listener != nullptr)
        {
            m_listener->onReceivedFromInterrupt();
        }
    }

    StartResult startResult{StartResult::OK}; ///< What start() returns
    UartCounters counts{};                    ///< What counters() returns
    std::vector<std::uint8_t> sent;           ///< The bytes the sends took, in order

  private:
    std::span<std::uint8_t> m_ring;
    std::size_t m_readPosition{0};
    std::size_t m_writePosition{0};
    AbsUartListener *m_listener{nullptr};
    bool m_started{false};
};

} // namespace quadrille::uart
