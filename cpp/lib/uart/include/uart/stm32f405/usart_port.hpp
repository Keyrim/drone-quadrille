#pragma once

#include "uart/models/uart_counters.hpp"
#include "uart/services/abs_uart_port.hpp"
#include "uart/services/send_queue.hpp"
#include "uart/stm32f405/usart_id.hpp"
#include "uart/utilities/ring_read.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::uart
{

class AbsUartListener;
struct UsartResources;

/**
 * @brief A USART of the flight controller board, 8N1, no flow control, through the DMA: one code
 *        for every USART, given what it is made of (usart_resources.cpp)
 *
 * A stream of the DMA receives into the receive ring, in circular mode; its half and its complete
 * transfer, and the idle line of the USART, tell the listener. send() puts the bytes into the send
 * ring, which another stream empties, one run of bytes after the other; sendInPlace() has it read a
 * long run where it is.
 * @note A USART, its pins, its two streams and their interrupts belong to the port started on it:
 *       one at once. Its interrupts have the priority of the most urgent that may call FreeRTOS.
 *       Made at start-up, never destroyed.
 * @note The interrupts only tell the listener and move the send ring: the bytes received are
 *       taken in the task of the user, with takeReceived().
 */
class UsartPort final : public AbsUartPort
{
  public:
    /** @brief The most bytes of a ring: a ring is moved by one transfer of the DMA at most, and
     *         NDTR, which counts it, has 16 bits */
    static constexpr std::size_t MAX_RING_SIZE = 0xFFFF;

  public:
    /**
     * @brief Constructor; nothing is touched
     * @param id The USART
     * @param baud The baud rate of the line, not 0; set as near as the clock of the USART allows,
     *        an eighth of it at the most (usart::lineRate())
     * @param receiveRing The bytes the DMA writes, not empty; its first MAX_RING_SIZE at most are
     *        used; must outlive the port
     * @param sendRing The bytes queued to send; its first MAX_RING_SIZE at most are used; must
     *        outlive the port. An empty sendRing makes a port that only receives: its TX pin and
     *        stream are not set up
     */
    UsartPort(UsartId id,
              std::uint32_t baud,
              std::span<std::uint8_t> receiveRing,
              std::span<std::uint8_t> sendRing);

    /** @brief Never destroyed: lives as long as the program */
    ~UsartPort() override = default;

    UsartPort(const UsartPort &) = delete;
    UsartPort(UsartPort &&) = delete;
    UsartPort &operator=(const UsartPort &) = delete;
    UsartPort &operator=(UsartPort &&) = delete;

  public:
    /**
     * @brief Set up the USART, its pins and its streams, and start receiving into the receive ring,
     *        from its start
     * @note Once the clocks of the chip are set: reads SystemCoreClock and the prescaler of the
     *       bus of the USART. Started again after stop(), the port counts from zero. Never at the
     *       same time as takeReceived(): its user orders the two.
     * @param listener Told from an interrupt when bytes came; must outlive the port
     * @return OK if the port runs; BUSY when a port of its USART, this one or another, is started
     */
    [[nodiscard]] StartResult start(AbsUartListener &listener) override;

    /**
     * @brief Stop the interrupts, the streams and the USART; drop the bytes not sent yet
     * @note Nothing when not started.
     */
    void stop() override;

    /**
     * @brief Take the bytes the DMA wrote since the last call, or since start()
     * @note In the task of the user, before the DMA laps them.
     * @return The bytes in place in the ring, in order, in two pieces when they wrap
     */
    [[nodiscard]] ring::Pieces takeReceived() override;

    /**
     * @brief Put bytes into the send ring, and start the DMA on them if it is idle
     * @param bytes The bytes to send
     * @return OK when they are all in the ring; FAILED when the port is not started, has no send
     *         ring, or the ring has no room for them all, and none is put
     */
    [[nodiscard]] SendResult send(std::span<const std::uint8_t> bytes) override;
    /**
     * @brief Put a head into the send ring, then have the DMA read a run where it is
     * @param head The bytes that go first, copied into the ring; may be empty
     * @param run The bytes that follow, 1 to MAX_RING_SIZE, in a memory the DMA reads: not in the
     *            CCM. They must stay where they are until they are sent.
     * @return OK when both are queued; FAILED as send() does, or when SendQueue::MAX_IN_PLACE runs
     *         wait already, and nothing is queued
     */
    [[nodiscard]] SendResult sendInPlace(std::span<const std::uint8_t> head,
                                         std::span<const std::uint8_t> run) override;

    /**
     * @brief Get what the USART counted of its line
     * @note A lap of the receive ring is counted at the read that finds it, from the interrupts of
     *       its half and of its end (ring::LapWatch): a lap by less than half the ring is not.
     * @return The overruns, the bytes received with a framing or a noise error, and the laps of the
     *         receive ring, since start()
     */
    [[nodiscard]] UartCounters counters() const override;

    /** @brief Handle the interrupt of the USART: the idle line, the overrun, framing and noise
     *         errors */
    void onUsartInterrupt();

    /** @brief Handle the interrupt of the receive stream: a half of the receive ring is written */
    void onReceiveDmaInterrupt();

    /** @brief Handle the interrupt of the send stream: a run is sent */
    void onSendDmaInterrupt();

  private:
    /** @brief Start the DMA on the next run to send, if any; the DMA is idle
     * @note In a critical section. */
    void startSendRun();

  private:
    const UsartId m_id;
    const UsartResources &m_resources; ///< What the USART is made of, a constant of the program
    const std::uint32_t m_baud;
    const std::span<std::uint8_t> m_receiveRing; ///< Written by the DMA; read by the user
    const bool m_sends;                          ///< It has a send ring

    AbsUartListener *m_listener{nullptr}; ///< Set by start(), before its interrupts
    std::size_t m_readPosition{0};        ///< Where the user stopped reading
    /** @brief The marks of the receive ring since the last read: from its interrupt */
    ring::LapWatch m_lapWatch;

    SendQueue m_sendQueue;        ///< Guarded by a critical section, as the three below
    std::size_t m_sendRunSize{0}; ///< The bytes the DMA sends; 0 when it is idle
    bool m_started{false};        ///< send() takes bytes

    /** @brief Counted by the interrupt of the USART, and the laps by takeReceived() */
    UartCounters m_counts{};
};

} // namespace quadrille::uart
