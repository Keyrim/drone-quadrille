#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/framing_decoder.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/stream_frame.hpp"

#include <driver/uart.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

class AbsLinkListener;

/**
 * @brief The UART link of the Wi-Fi module: UART_NUM_1, TX on GPIO4 and RX on GPIO3, 8N1, no flow
 *        control, a byte stream of frames (encodeStreamFrame()) both ways, over the UART driver of
 *        ESP-IDF
 * @note UART_NUM_1 belongs to this class: one object, made at start-up, never destroyed. The
 *       driver allocates its rings and its queue of events in start(), at start-up, and gives
 *       them back in stop().
 * @note A receive task, which waits on the queue of events of the driver, reads the bytes, cuts
 *       them into blocks with a FramingDecoder and gives each to the listener: the listener,
 *       which takes a lock, is never called from an interrupt. The task has the priority below
 *       the tasks of the clocks.
 */
class EspUartLink final : public AbsLink
{
  public:
    /** @brief The depth of the stack of the receive task, in bytes, as ESP-IDF counts it: the
     *         decoder, the read of the driver and a call of the listener, which queues the block;
     *         minimumFreeStackBytes() measures what is left */
    static constexpr std::size_t STACK_DEPTH = 3584;

    /** @brief The bytes of the receive ring of the driver, behind the FIFO of 128 bytes: the task
     *         empties it at each event, and may be held that long before it is full, 22 ms at
     *         921600 baud, 10 ms at 2 Mbaud */
    static constexpr std::size_t RECEIVE_RING_SIZE = 2048;

    /** @brief The bytes the driver takes in its send ring for one write, at the most, besides the
     *         frame: the descriptor item of the write, 20 bytes, the header of the item of the
     *         frame, 8, and the 3 of its alignment */
    static constexpr std::size_t SEND_WRITE_OVERHEAD = 31;

    /** @brief The bytes of the send ring of the driver: the window of the neighbour,
     *         MAX_IN_FLIGHT_PER_NEIGHBOUR frames of the largest size, and two more for the
     *         acknowledgements, the greetings, the blocks with no acknowledgement sent among them
     *         and the space a wrap of the ring leaves unused, each with the cost of a write; and
     *         the room send() asks before it writes, twice a frame and its cost, which keeps a
     *         write from ever waiting for the ring */
    static constexpr std::size_t SEND_RING_SIZE =
        ((MAX_IN_FLIGHT_PER_NEIGHBOUR + 2U) + 2U) *
        (framing::STREAM_FRAME_SIZE + SEND_WRITE_OVERHEAD);

    /** @brief The events the queue of the driver holds */
    static constexpr std::size_t EVENT_QUEUE_SIZE = 32;

    /** @brief The bytes the task reads at once into its scratch buffer */
    static constexpr std::size_t READ_SIZE = 256;

  public:
    /**
     * @brief Constructor; nothing is touched, the mutexes are made
     * @param baud The baud rate of the line, not 0
     */
    explicit EspUartLink(std::uint32_t baud);

    /** @brief Never destroyed: lives as long as the program */
    ~EspUartLink() override = default;

    EspUartLink(const EspUartLink &) = delete;
    EspUartLink(EspUartLink &&) = delete;
    EspUartLink &operator=(const EspUartLink &) = delete;
    EspUartLink &operator=(EspUartLink &&) = delete;

  public:
    /**
     * @brief Make the receive task, if not yet, install the driver on UART_NUM_1 and start
     *        receiving
     * @note Started again after stop(), the link gives the task the new listener, and counts from
     *       zero.
     * @return OK if the link runs; NO_CONTEXT when the task or the driver could not be made, or
     *         when a link of UART_NUM_1, this one or another, is already started
     */
    [[nodiscard]] StartResult start(AbsLinkListener &listener) override;

    /**
     * @brief Stop the receive task, delete the driver and drop the bytes not sent yet
     * @note Returns once the task no longer reads the driver and no call of the listener runs;
     *       nothing when not started. It waits for the task to see the request, at most the time
     *       it waits on the queue of events.
     */
    void stop() override;

    /** @brief Does nothing: the link gives its blocks from its own receive task */
    void receivePending() override;

    /**
     * @brief Frame a block and write it to the driver, which does not wait for it
     * @param to Not read: the line has one neighbour
     * @note Called by the task of datalink only, never from an interrupt.
     * @return OK when the frame is in the send ring of the driver; FAILED when the link is not
     *         started, the block is longer than BLOCK_SIZE, or the ring has no room for the whole
     *         frame
     */
    [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> block) override;

    /** @brief Send a block to neighbour 0, the one neighbour of the line, as send() does */
    [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> block) override;

    /** @brief Does nothing: send() puts each frame in the ring at once; always returns 0 */
    [[nodiscard]] std::size_t flush() override;

    /**
     * @brief Get what the link dropped or lost before it gave a block
     * @note lostBytes counts the overflows of the FIFO and of the receive ring, lineErrors the
     *       framing and parity errors. The counts of the decoder are those of its last read. Takes
     *       no lock of the link but its own, held for a copy: it may be called under the lock of
     *       datalink.
     * @return The counts since start()
     */
    [[nodiscard]] TransportCounters counters() const override;

    /**
     * @brief Get the least stack the receive task has ever left free
     * @return The bytes, 0 when the task is not made
     */
    [[nodiscard]] std::uint32_t minimumFreeStackBytes() const;

  private:
    /** @brief The entry of the receive task, given the link */
    static void TaskEntry(void *link);

    /** @brief The loop of the receive task: waits for a start, then serves the events until the
     *         stop */
    [[noreturn]] void run();

    /** @brief Serve the events of the driver until stop() asks to end, then tell it */
    void serve();

    /** @brief Handle an event of the driver: read the bytes, or count the error */
    void handle(const uart_event_t &event);

    /** @brief Read every byte the driver holds, and give the blocks they hold to the listener */
    void readReceived();

    /** @brief Count a time bytes were lost, under the lock of the counts */
    void addLostBytes();

    /** @brief Count a line error, under the lock of the counts */
    void addLineError();

  private:
    const std::uint32_t m_baud;

    AbsLinkListener *m_listener{nullptr}; ///< Guarded by m_callMutex
    StaticSemaphore_t m_callMutexBuffer{};
    SemaphoreHandle_t m_callMutex{nullptr}; ///< Held by the task while it handles an event
    std::array<StackType_t, STACK_DEPTH> m_stack{};
    StaticTask_t m_taskBuffer{};
    std::atomic<TaskHandle_t> m_task{nullptr}; ///< Written once by start(), read by any task

    StaticSemaphore_t m_endBuffer{};
    SemaphoreHandle_t m_end{nullptr}; ///< Given by the task when it leaves serve(), taken by stop()
    std::atomic<bool> m_serving{false}; ///< Set by start(), cleared by stop(); read by the task
    QueueHandle_t m_events{nullptr};    ///< Made by the driver in start(); read by the task

    StaticSemaphore_t m_sendMutexBuffer{};
    SemaphoreHandle_t m_sendMutex{nullptr}; ///< Guards m_started and the use of the driver to send
    bool m_started{false};                  ///< Guarded by m_sendMutex
    std::array<std::uint8_t, framing::STREAM_FRAME_SIZE> m_frame{}; ///< Guarded by m_sendMutex

    std::array<std::uint8_t, READ_SIZE> m_readBuffer{}; ///< Used by the task only
    std::array<std::uint8_t, FramingDecoder::DECODER_BUFFER_SIZE> m_decoderBuffer{};
    FramingDecoder m_decoder{m_decoderBuffer}; ///< Guarded by m_callMutex

    StaticSemaphore_t m_countsMutexBuffer{};
    SemaphoreHandle_t m_countsMutex{nullptr}; ///< Guards m_counts, held for a copy
    TransportCounters m_counts{}; ///< Written by the task and start(), read by counters()
};

} // namespace quadrille::datalink
