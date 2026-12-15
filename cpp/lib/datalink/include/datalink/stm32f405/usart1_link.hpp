#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/framing_decoder.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/stream_frame.hpp"
#include "uart/services/byte_ring.hpp"

#include <FreeRTOS.h>
#include <semphr.h>
#include <task.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

class AbsLinkListener;

/**
 * @brief The UART link of the flight controller board: USART1, TX on PB6 and RX on PB7, 8N1, no
 *        flow control, a byte stream of frames (encodeStreamFrame()) both ways, through the DMA
 *
 * The DMA 2 receives into a ring, stream 2 in circular mode; its half and its complete transfer,
 * and the idle line of USART1, notify a receive task, which cuts the bytes into blocks with a
 * FramingDecoder and gives each to the listener. send() frames a block into a send ring, which
 * stream 7 empties, one run of bytes after the other.
 * @note USART1, DMA 2 streams 2 and 7, and their interrupts belong to this class: one object,
 *       made at start-up, never destroyed. Its interrupts have the priority of the most urgent
 *       that may call FreeRTOS; its receive task the priority below the tasks of the clocks.
 * @note The interrupts only notify the task and move the send ring: the listener, which takes a
 *       lock, is called by the task only.
 */
class Usart1Link final : public AbsLink
{
  public:
    /** @brief The depth of the stack of the receive task, in words: 2 KB, for the decoder and a
     *         call of the listener, which queues the block; minimumFreeStackWords() measures what
     *         is left */
    static constexpr std::size_t STACK_DEPTH = 512;

    /** @brief The bytes of the receive ring. While the bytes come without a pause, the task reads
     *         them at each half of it, 512 bytes, 5.6 ms at 921600 baud: the most a block waits in
     *         the ring, and the least the task has to read it before the DMA writes over it */
    static constexpr std::size_t RECEIVE_RING_SIZE = 1024;

    /** @brief The bytes of the send ring: the window of the neighbour, MAX_IN_FLIGHT_PER_NEIGHBOUR
     *         frames of the largest size, and two more for the acknowledgements, the greetings and
     *         the blocks with no acknowledgement sent among them */
    static constexpr std::size_t SEND_RING_SIZE =
        (MAX_IN_FLIGHT_PER_NEIGHBOUR + 2U) * framing::STREAM_FRAME_SIZE;

  public:
    /**
     * @brief Constructor; nothing is touched, the mutex is made
     * @param baud The baud rate of the line, not 0; set as near as the clock of USART1 allows
     */
    explicit Usart1Link(std::uint32_t baud);

    /** @brief Never destroyed: lives as long as the program */
    ~Usart1Link() override = default;

    Usart1Link(const Usart1Link &) = delete;
    Usart1Link(Usart1Link &&) = delete;
    Usart1Link &operator=(const Usart1Link &) = delete;
    Usart1Link &operator=(Usart1Link &&) = delete;

  public:
    /**
     * @brief Make the receive task, if not yet, set up USART1 and the DMA, and start receiving
     * @note Once the clocks of the chip are set: reads SystemCoreClock and the prescaler of APB2.
     *       Started again after stop(), the link gives the task the new listener, and counts from
     *       zero.
     * @return OK if the link runs; NO_CONTEXT when the task could not be made, or when a link of
     *         USART1, this one or another, is already started
     */
    [[nodiscard]] StartResult start(AbsLinkListener &listener) override;

    /**
     * @brief Stop the DMA, the interrupts and USART1; drop the bytes not sent yet
     * @note Returns once no call of the listener runs; nothing when not started.
     */
    void stop() override;

    /**
     * @brief Frame a block into the send ring, and start the DMA on it if it is idle
     * @param to Not read: the line has one neighbour
     * @return OK when the frame is in the ring; FAILED when the link is not started, the block is
     *         longer than BLOCK_SIZE, or the ring has no room for the whole frame
     */
    [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> block) override;

    /** @brief Send a block to neighbour 0, the one neighbour of the line, as send() does */
    [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> block) override;

    /** @brief Does nothing: send() puts each frame in the ring at once; always returns 0 */
    [[nodiscard]] std::size_t flush() override;

    /**
     * @brief Get what the link dropped or lost before it gave a block
     * @note lostBytes counts the overruns of USART1, lineErrors the bytes received with a framing
     *       or a noise error. A ring the DMA wrote over before the task read it shows only in the
     *       frames it cut. The counts of the decoder are those of its last read of the ring.
     * @return The counts since start()
     */
    [[nodiscard]] TransportCounters counters() const override;

    /**
     * @brief Get the least stack the receive task has ever left free
     * @return The words, 0 when the task is not made
     */
    [[nodiscard]] std::uint32_t minimumFreeStackWords() const;

    /** @brief Handle the interrupt of USART1: the idle line, the overrun, framing and noise errors
     */
    void onUsartInterrupt();

    /** @brief Handle the interrupt of DMA 2 stream 2: a half of the receive ring is written */
    void onReceiveDmaInterrupt();

    /** @brief Handle the interrupt of DMA 2 stream 7: a run of the send ring is sent */
    void onSendDmaInterrupt();

  private:
    /** @brief The entry of the receive task, given the link */
    static void TaskEntry(void *link);

    /** @brief The loop of the receive task: waits for a notification, then reads the ring */
    [[noreturn]] void run();

    /** @brief Give the blocks of the bytes received since the last read to the listener */
    void readReceived(AbsLinkListener &listener);

    /** @brief Notify the receive task, from an interrupt */
    void notifyFromInterrupt();

    /** @brief Start the DMA on the oldest run of the send ring, if any; the DMA is idle
     * @note In a critical section. */
    void startSendRun();

  private:
    const std::uint32_t m_baud;

    AbsLinkListener *m_listener{nullptr}; ///< Guarded by m_callMutex
    StaticSemaphore_t m_callMutexBuffer{};
    SemaphoreHandle_t m_callMutex{nullptr}; ///< Held by the task while it reads the ring
    std::array<StackType_t, STACK_DEPTH> m_stack{};
    StaticTask_t m_taskBuffer{};
    TaskHandle_t m_task{nullptr}; ///< Made by the first start(), before any interrupt

    /** @brief Written by the DMA; read by the task */
    std::array<std::uint8_t, RECEIVE_RING_SIZE> m_receiveRing{};
    std::size_t m_readPosition{0}; ///< Where the task stopped reading; guarded by m_callMutex
    std::array<std::uint8_t, FramingDecoder::DECODER_BUFFER_SIZE> m_decoderBuffer{};
    FramingDecoder m_decoder{m_decoderBuffer}; ///< Guarded by m_callMutex

    std::array<std::uint8_t, framing::STREAM_FRAME_SIZE> m_frame{}; ///< send(): one caller at once
    std::array<std::uint8_t, SEND_RING_SIZE> m_sendBuffer{};
    uart::ByteRing m_sendRing{m_sendBuffer}; ///< Guarded by a critical section, as the two below
    std::size_t m_sendRunSize{0};            ///< The bytes the DMA sends; 0 when it is idle
    bool m_started{false};                   ///< send() takes frames

    /** @brief Guarded by a critical section: lostBytes and lineErrors counted by the interrupt of
     *         USART1, the counts of the decoder copied by the task after each read */
    TransportCounters m_counts{};
};

} // namespace quadrille::datalink
