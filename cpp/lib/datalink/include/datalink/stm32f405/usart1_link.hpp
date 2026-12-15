#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/framing_decoder.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/stream_frame.hpp"
#include "uart/services/abs_uart_listener.hpp"
#include "uart/services/abs_uart_port.hpp"
#include "worker/services/abs_worker.hpp"
#include "worker/services/abs_worker_listener.hpp"

#include <FreeRTOS.h>
#include <FreeRTOSConfig.h>
#include <semphr.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

class AbsLinkListener;

/**
 * @brief The UART link of the flight controller board: a byte stream of frames
 *        (encodeStreamFrame()) both ways, over a port of uart, read in the task of a worker
 *
 * The port receives into its ring, and tells the link from an interrupt that bytes came; the link
 * wakes its worker, whose task cuts the bytes into blocks with a FramingDecoder and gives each to
 * the listener. send() frames a block into the send ring of the port, which sends it.
 * @note One object, made at start-up, never destroyed. Its port has the rings of RECEIVE_RING_SIZE
 *       and SEND_RING_SIZE; its worker the stack of STACK_DEPTH and the priority TASK_PRIORITY.
 * @note The interrupts only wake the worker: the listener, which takes a lock, is called in the
 *       task of the worker only.
 */
class Usart1Link final : public AbsLink,
                         private uart::AbsUartListener,
                         private worker::AbsWorkerListener
{
  public:
    /** @brief The depth of the stack of the task of its worker, in words: 2 KB, for the decoder and
     *         a call of the listener, which queues the block; minimumFreeStackWords() of the
     *         worker measures what is left */
    static constexpr std::size_t STACK_DEPTH = 512;

    /** @brief The priority of the task of its worker: below the tasks of the clocks, above the
     *         task of datalink, so that it is never late behind its work */
    static constexpr UBaseType_t TASK_PRIORITY = configMAX_PRIORITIES - 2U;

    /** @brief The bytes of the receive ring of its port. While the bytes come without a pause, the
     *         task reads them at each half of it, 512 bytes, 5.6 ms at 921600 baud: the most a
     *         block waits in the ring, and the least the task has to read it before the DMA writes
     *         over it */
    static constexpr std::size_t RECEIVE_RING_SIZE = 1024;

    /** @brief The bytes of the send ring of its port: the window of the neighbour,
     *         MAX_IN_FLIGHT_PER_NEIGHBOUR frames of the largest size, and two more for the
     *         acknowledgements, the greetings and the blocks with no acknowledgement sent among
     *         them */
    static constexpr std::size_t SEND_RING_SIZE =
        (MAX_IN_FLIGHT_PER_NEIGHBOUR + 2U) * framing::STREAM_FRAME_SIZE;

  public:
    /**
     * @brief Constructor; nothing is touched, the mutex is made
     * @param port The port of the line, with a receive ring of RECEIVE_RING_SIZE and a send ring
     *        of SEND_RING_SIZE; must outlive the link
     * @param worker The worker that reads the port, with a stack of STACK_DEPTH at TASK_PRIORITY;
     *        started by the first start(); must outlive the link
     */
    Usart1Link(uart::AbsUartPort &port, worker::AbsWorker &worker);

    /** @brief Never destroyed: lives as long as the program */
    ~Usart1Link() override = default;

    Usart1Link(const Usart1Link &) = delete;
    Usart1Link(Usart1Link &&) = delete;
    Usart1Link &operator=(const Usart1Link &) = delete;
    Usart1Link &operator=(Usart1Link &&) = delete;

  public:
    /**
     * @brief Start the worker, if not yet, then the port, and start receiving
     * @note Once the clocks of the chip are set: the port reads them. Started again after stop(),
     *       the link gives its blocks to the new listener, and counts from zero; its worker,
     *       started once, keeps the link as its listener.
     * @return OK if the link runs; NO_CONTEXT when the worker could not start, or when the port is
     *         started already, by this link or another
     */
    [[nodiscard]] StartResult start(AbsLinkListener &listener) override;

    /**
     * @brief Stop the port; drop the bytes not sent yet
     * @note Returns once no call of the listener runs; nothing when not started.
     */
    void stop() override;

    /**
     * @brief Frame a block into the send ring of the port, which sends it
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
     * @note lostBytes counts the overruns of the port, lineErrors the bytes received with a
     *       framing or a noise error. A ring the DMA wrote over before the task read it shows only
     *       in the frames it cut. The counts of the decoder are those of its last read of the
     *       ring.
     * @return The counts since start()
     */
    [[nodiscard]] TransportCounters counters() const override;

  private:
    /** @brief Wake the worker, from the interrupt of the port: bytes came */
    void onReceivedFromInterrupt() override;

    /** @brief In the task of the worker: give the blocks received since the last read to the
     *         listener, if started */
    void onWakeUp() override;

    /** @brief Give the blocks of the bytes received since the last read to the listener */
    void readReceived(AbsLinkListener &listener);

  private:
    uart::AbsUartPort &m_port;
    worker::AbsWorker &m_worker;
    bool m_workerStarted{false}; ///< By the first start() that reached it

    AbsLinkListener *m_listener{nullptr}; ///< Guarded by m_callMutex
    StaticSemaphore_t m_callMutexBuffer{};
    SemaphoreHandle_t m_callMutex{nullptr}; ///< Held by the worker while it reads the port

    std::array<std::uint8_t, FramingDecoder::DECODER_BUFFER_SIZE> m_decoderBuffer{};
    FramingDecoder m_decoder{m_decoderBuffer}; ///< Guarded by m_callMutex

    std::array<std::uint8_t, framing::STREAM_FRAME_SIZE> m_frame{}; ///< send(): one caller at once

    /** @brief Guarded by a critical section: the counts of the decoder, copied by the worker after
     *         each read; lostBytes and lineErrors are read from the port */
    TransportCounters m_counts{};
};

} // namespace quadrille::datalink
