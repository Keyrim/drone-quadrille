#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_bulk_link.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/framing_decoder.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/stream_frame.hpp"
#include "uart/services/abs_uart_listener.hpp"
#include "uart/services/abs_uart_port.hpp"

#include <act_os/critical_section.hpp>
#include <act_os/mutex.hpp>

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
 * @brief The UART link of the flight controller board: a byte stream of encoded frames
 *        (encodeStreamFrame()) both ways, over a port of uart, read in the thread of its listener
 *
 * A bulk block goes as an encoded frame of its header, a delimiter before it
 * (encodeStreamFrameBeforeRaw()), then its payload raw, which the DMA reads where it is: neither
 * copied nor encoded. The board sends bulk blocks, and receives none.
 *
 * The port receives into its ring, and tells the link from an interrupt that bytes came; the link
 * tells its listener, AbsLinkListener::onReceiveDue(), whose thread then calls receivePending():
 * the link cuts the bytes into frames with a FramingDecoder and gives each to the listener there.
 * send() encodes a frame into the send ring of the port, which sends it.
 * @note One object, made at start-up, never destroyed. Its port has the rings of RECEIVE_RING_SIZE
 *       and SEND_RING_SIZE.
 * @note The interrupts only tell the listener: the frames, whose listener takes a lock, are given
 *       in the thread of the listener only. That thread reads the ring at each half of it at the
 *       latest, or the DMA writes over it.
 */
class Usart1Link final : public AbsLink, public AbsBulkLink, private uart::AbsUartListener
{
  public:
    /** @brief The bytes of the receive ring of its port. While the bytes come without a pause,
     *         the thread of the listener reads them at each half of it, 1024 bytes, 1 ms at 10.5
     *         Mbaud: the most an encoded frame waits in the ring, and the least the thread has
     *         to read it before the DMA writes over it */
    static constexpr std::size_t RECEIVE_RING_SIZE = 2048;

    /** @brief The bytes of the send ring of its port: the window of the neighbour,
     *         MAX_IN_FLIGHT_PER_NEIGHBOUR encoded frames of the largest size, and two more for the
     *         acknowledgements, the greetings and the frames with no acknowledgement sent among
     *         them */
    static constexpr std::size_t SEND_RING_SIZE =
        (MAX_IN_FLIGHT_PER_NEIGHBOUR + 2U) * framing::STREAM_FRAME_SIZE;

  public:
    /**
     * @brief Constructor; nothing is touched
     * @param port The port of the line, with a receive ring of RECEIVE_RING_SIZE and a send ring
     *        of SEND_RING_SIZE; must outlive the link
     */
    explicit Usart1Link(uart::AbsUartPort &port);

    /** @brief Never destroyed: lives as long as the program */
    ~Usart1Link() override = default;

    Usart1Link(const Usart1Link &) = delete;
    Usart1Link(Usart1Link &&) = delete;
    Usart1Link &operator=(const Usart1Link &) = delete;
    Usart1Link &operator=(Usart1Link &&) = delete;

  public:
    /**
     * @brief Start the port, and start receiving
     * @note Once the clocks of the chip are set: the port reads them. Started again after stop(),
     *       the link gives its frames to the new listener, and counts from zero.
     * @return OK if the link runs; NO_CONTEXT when the port is started already, by this link or
     *         another
     */
    [[nodiscard]] StartResult start(AbsLinkListener &listener) override;

    /**
     * @brief Stop the port; drop the bytes not sent yet
     * @note Returns once no call of the listener runs; nothing when not started.
     */
    void stop() override;

    /**
     * @brief Give the listener the frames of the bytes received since the last call, if started
     * @note In the thread of the listener, never at once with itself.
     */
    void receivePending() override;

    /**
     * @brief Encode a frame into the send ring of the port, which sends it
     * @param to Not read: the line has one neighbour
     * @return OK when the encoded frame is in the ring; FAILED when the link is not started, the
     *         frame is longer than FRAME_SIZE, or the ring has no room for the whole encoded frame
     */
    [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> frame) override;

    /** @brief Send a frame to neighbour 0, the one neighbour of the line, as send() does */
    [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> frame) override;

    /** @brief Give the acknowledgements of bulk blocks to a listener, in the thread of
     *         receivePending() */
    void setBulkListener(AbsBulkListener *listener) override;
    /**
     * @brief Queue a bulk block: its header encoded into the send ring, its payload read in place
     * @param to Not read: the line has one neighbour
     * @return OK when both are queued; FAILED as send() does, or when the port holds as many
     *         payloads as it can
     */
    [[nodiscard]] SendResult sendBulk(Neighbour to, std::span<const std::uint8_t> block) override;
    /** @brief Send an acknowledgement, as send() does */
    [[nodiscard]] SendResult sendBulkAck(Neighbour to, std::span<const std::uint8_t> ack) override;
    /** @brief Does nothing: send() puts each encoded frame in the ring at once; always returns 0 */
    [[nodiscard]] std::size_t flush() override;

    /**
     * @brief Get what the link dropped or lost before it gave a frame
     * @note lostBytes counts the overruns of the port and the laps of its receive ring, the
     *       bytes the DMA wrote over before the thread read them; lineErrors the bytes received
     *       with a framing or a noise error. A lap by less than half the ring is not counted, and
     *       shows only in the encoded frames it cut. The counts of the decoder are those of its
     *       last read of the ring.
     * @return The counts since start()
     */
    [[nodiscard]] TransportCounters counters() const override;

  private:
    /** @brief From the interrupt of the port: bytes came; tells the listener, if started */
    void onReceivedFromInterrupt() override;

  private:
    uart::AbsUartPort &m_port;

    /** @brief The listener, guarded by m_callMutex; also read by the interrupt of the port, which
     *         runs only while the port is started, so while it is set */
    std::atomic<AbsLinkListener *> m_listener{nullptr};
    std::atomic<AbsBulkListener *> m_bulkListener{nullptr}; ///< nullptr: they are dropped
    /** @brief Held while the bytes are given to the listener, and while it changes */
    act::os::Mutex m_callMutex;

    std::array<std::uint8_t, FramingDecoder::DECODER_BUFFER_SIZE> m_decoderBuffer{};
    FramingDecoder m_decoder{m_decoderBuffer}; ///< Guarded by m_callMutex

    std::array<std::uint8_t, framing::STREAM_FRAME_SIZE>
        m_encodedFrame{}; ///< send(): one caller at once

    /** @brief Guards m_counts: a copy of a few words, which counters() reads from any thread */
    mutable act::os::CriticalSection m_countsGuard;
    /** @brief The counts of the decoder, copied after each read; lostBytes and lineErrors are read
     *         from the port */
    TransportCounters m_counts{};
};

} // namespace quadrille::datalink
