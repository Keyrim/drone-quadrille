#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_bulk_link.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/framing_decoder.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/stream_frame.hpp"

#include <driver/uhci.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <hal/dma_types.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

class AbsBulkListener;
class AbsLinkListener;

/**
 * @brief The UART link of the Wi-Fi module: UART_NUM_1, TX on GPIO4 and RX on GPIO3, 8N1, no flow
 *        control, a byte stream of encoded frames (encodeStreamFrame()) both ways, moved by the
 *        DMA through the UHCI driver of ESP-IDF
 *
 * The DMA writes the bytes received into a ring, in pieces: a piece ends when it is full, or when
 * the line goes idle. The FIFO of 128 bytes, 0.12 ms at 10.5 Mbaud, is emptied with no interrupt.
 * The payload of a bulk block follows the encoded frame of its header raw, and is copied once, from
 * the ring to the place its listener gives.
 * @note UART_NUM_1 and the UHCI controller belong to this class: one object, made at start-up,
 *       never destroyed. The driver allocates its descriptors in start(), at start-up, and gives
 *       them back in stop().
 * @note The driver tells one piece per interrupt, even when two ended before it: it then names the
 *       wrong piece for ever. The link takes from it only that something came, and reads in the
 *       descriptors of the DMA themselves which pieces are written.
 * @note A receive task, which waits for the interrupt, cuts the pieces into frames with a
 *       FramingDecoder and gives each to the listener: the listener, which takes a lock, is never
 *       called from an interrupt. The task has the priority below the tasks of the clocks.
 */
class EspUartLink final : public AbsLink, public AbsBulkLink
{
  public:
    /** @brief The depth of the stack of the receive task, in bytes, as ESP-IDF counts it: the
     *         decoder, the read of the driver and a call of the listener, which queues the frame;
     *         minimumFreeStackBytes() measures what is left */
    static constexpr std::size_t STACK_DEPTH = 3584;

    /** @brief The pieces of the receive ring, each written by the DMA until it is full or the line
     *         goes idle */
    static constexpr std::size_t RECEIVE_PIECES = 32;
    /** @brief The bytes of the receive ring: the task may be held for the time the DMA takes to go
     *         round it, 15 ms at 10.5 Mbaud, 170 ms at 921600 baud */
    static constexpr std::size_t RECEIVE_RING_SIZE = RECEIVE_PIECES * 512;
    /** @brief The encoded frames sent, held until the DMA took them: the window of the
     *         neighbour, and two more for the acknowledgements, the greetings and the frames
     *         with no acknowledgement sent among them */
    static constexpr std::size_t SEND_FRAMES = MAX_IN_FLIGHT_PER_NEIGHBOUR + 2U;

  public:
    /**
     * @brief Constructor; nothing is touched, the mutexes are made
     * @param baud The baud rate of the line, not 0. ESP-IDF gives 5 Mbaud as the most of the chip;
     *        above, the divider is set as near as it can be, and it worked up to 10.5 Mbaud
     *        (docs/architecture/components/datalink.md)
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
     * @brief Make the receive task, if not yet, set UART_NUM_1 up with the UHCI driver, and
     *        start receiving
     * @note Started again after stop(), the link gives the task the new listener, and counts from
     *       zero.
     * @return OK if the link runs; NO_CONTEXT when the task or the driver could not be made, or
     *         when a link of UART_NUM_1, this one or another, is already started
     */
    [[nodiscard]] StartResult start(AbsLinkListener &listener) override;

    /**
     * @brief Stop the receive task, delete the driver and drop the bytes not sent yet
     * @note Returns once the task no longer reads the ring and no call of the listener runs;
     *       nothing when not started. It waits for the task to see the request, at most the time
     *       it waits for a piece.
     */
    void stop() override;

    /** @brief Does nothing: the link gives its frames from its own receive task */
    void receivePending() override;

    /**
     * @brief Encode a frame and give it to the DMA, which does not wait for it
     * @param to Not read: the line has one neighbour
     * @note Called by the task of datalink only, never from an interrupt.
     * @return OK when the encoded frame is queued for the DMA; FAILED when the link is not started,
     *         the frame is longer than FRAME_SIZE, or SEND_FRAMES encoded frames wait already
     */
    [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> frame) override;

    /** @brief Send a frame to neighbour 0, the one neighbour of the line, as send() does */
    [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> frame) override;

    /** @brief Give the bulk blocks and their acknowledgements to a listener, in the receive task */
    void setBulkListener(AbsBulkListener *listener) override;
    /** @brief Sends nothing: the bulk blocks go from the board to the ground, never back
     *  @return FAILED */
    [[nodiscard]] SendResult sendBulk(Neighbour to, std::span<const std::uint8_t> block) override;
    /** @brief Send an acknowledgement, as send() does */
    [[nodiscard]] SendResult sendBulkAck(Neighbour to, std::span<const std::uint8_t> ack) override;
    /** @brief Does nothing: send() queues each encoded frame at once; always returns 0 */
    [[nodiscard]] std::size_t flush() override;

    /**
     * @brief Get what the link dropped or lost before it gave a frame
     * @note lostBytes counts the overflows of the FIFO and the times the DMA went round the
     *       ring over what was not read, the task late: it then starts again;
     *       lineErrors the framing errors. The flags of the UART are read at each piece: several
     *       errors in one piece count for one. The counts of the decoder are those of its last
     *       read. Takes no lock of the link but its own, held for a copy: it may be called under
     * the lock of datalink.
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
    /** @brief From the interrupt of the DMA: a piece of the ring at least is written, or a part of
     * it before the line went idle */
    static bool OnPieceReceived(uhci_controller_handle_t controller,
                                const uhci_rx_event_data_t *event,
                                void *link);
    /** @brief From the interrupt of the DMA: the oldest encoded frame queued is sent */
    static bool OnFrameSent(uhci_controller_handle_t controller,
                            const uhci_tx_done_event_data_t *event,
                            void *link);
    /** @brief Set the UART, its pins and its DMA up, and start receiving @return Whether it is
     *         done; else nothing is left set up */
    [[nodiscard]] bool setUp();
    /** @brief Stop the DMA and give the driver back */
    void tearDown();
    /** @brief The loop of the receive task: waits for a start, then serves the pieces until the
     *         stop */
    [[noreturn]] void run();
    /** @brief Serve the pieces of the ring until stop() asks to end, then tell it */
    void serve();
    /** @brief Start to receive in the ring, from its start @return Whether it is done */
    [[nodiscard]] bool startReceiving();
    /**
     * @brief Read the pieces the DMA wrote since the last time
     * @return How many it read
     */
    [[nodiscard]] std::size_t readPieces();
    /** @brief Decode the encoded frames a piece holds, and give each to its listener */
    void read(std::span<const std::uint8_t> piece);
    /** @brief Give a decoded frame to its listener: a frame of the link layer, or what the bulk
     *         lane sends the same way; the header of a bulk block has the bytes that follow
     *         taken raw */
    void give(std::span<const std::uint8_t> decoded);
    /** @brief Count the errors the flags of the UART tell, and clear them */
    void countLineFlags();

  private:
    const std::uint32_t m_baud;
    AbsLinkListener *m_listener{nullptr};                   ///< Guarded by m_callMutex
    std::atomic<AbsBulkListener *> m_bulkListener{nullptr}; ///< nullptr: the blocks are skipped
    StaticSemaphore_t m_callMutexBuffer{};
    SemaphoreHandle_t m_callMutex{nullptr}; ///< Held by the task while it reads pieces
    std::array<StackType_t, STACK_DEPTH> m_stack{};
    StaticTask_t m_taskBuffer{};
    std::atomic<TaskHandle_t> m_task{nullptr}; ///< Written once by start(), read by any task
    StaticSemaphore_t m_endBuffer{};
    SemaphoreHandle_t m_end{nullptr}; ///< Given by the task when it leaves serve(), taken by stop()
    std::atomic<bool> m_serving{false}; ///< Set by start(), cleared by stop(); read by the task
    uhci_controller_handle_t m_controller{nullptr}; ///< Made by start(), while started

    StaticSemaphore_t m_dueBuffer{};
    SemaphoreHandle_t m_due{nullptr}; ///< Given by the interrupt: a piece is written
    /** @brief The descriptor of the next piece to read, in the circle the driver made; written by
     *         start(), then by the task */
    volatile dma_descriptor_align4_t *m_next{nullptr};
    /** @brief The descriptor before it. The DMA has it, unless it went round the ring over the
     *         pieces not read */
    volatile dma_descriptor_align4_t *m_last{nullptr};
    std::atomic<std::uint32_t> m_ringFull{0}; ///< The times the DMA went round the ring
    /** @brief Written by the DMA, a piece at a time */
    alignas(std::uint32_t) std::array<std::uint8_t, RECEIVE_RING_SIZE> m_ring{};

    StaticSemaphore_t m_sendMutexBuffer{};
    SemaphoreHandle_t m_sendMutex{nullptr}; ///< Guards m_started and what follows, to send
    bool m_started{false};                  ///< Guarded by m_sendMutex
    /** @brief The encoded frames, read by the DMA, used in a circle; guarded by m_sendMutex */
    std::array<std::array<std::uint8_t, framing::STREAM_FRAME_SIZE>, SEND_FRAMES> m_encodedFrames{};
    std::uint32_t m_framesQueued{0};            ///< Ever, modulo 2^32; guarded by m_sendMutex
    std::atomic<std::uint32_t> m_framesSent{0}; ///< Ever, modulo 2^32; from the interrupt

    std::array<std::uint8_t, FramingDecoder::DECODER_BUFFER_SIZE> m_decoderBuffer{};
    FramingDecoder m_decoder{m_decoderBuffer}; ///< Guarded by m_callMutex
    StaticSemaphore_t m_countsMutexBuffer{};
    SemaphoreHandle_t m_countsMutex{nullptr}; ///< Guards m_counts, held for a copy
    TransportCounters m_counts{}; ///< Written by the task and start(), read by counters()
};

} // namespace quadrille::datalink
