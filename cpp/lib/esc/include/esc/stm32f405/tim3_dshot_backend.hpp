#pragma once

#include "esc/models/esc_commands.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "esc/services/abs_esc_requester.hpp"
#include "esc/services/dshot_pacer.hpp"
#include "esc/services/dshot_request.hpp"
#include "esc/utilities/dshot_frame.hpp"

#include <cstddef>
#include <cstdint>

namespace quadrille::esc
{

/**
 * @brief The four outputs of the flight controller board, in DShot300: the output n on the channel
 *        n of TIM3, PA6, PA7, PB0 and PB1
 *
 * TIM3 runs all the time, a bit a turn, its lines low between two frames. A frame is a burst given
 * once to the stream 7 of DMA 1: at each turn of TIM3, its request of the channel 3 writes the four
 * compare registers, loaded together at the next turn. TIM6 gives the beat, FRAME_PERIOD after the
 * start of the last frame, and DshotPacer says which frame leaves: none starts by itself.
 * @note TIM3, TIM6, the stream and their interrupts belong to the backend started: one at once. The
 *       two interrupts have the priority of the most urgent that may call FreeRTOS: neither cuts
 *       the other, and a critical section holds them both.
 * @note Made at start-up, never destroyed, in the main memory: DMA 1 does not reach the CCM.
 */
class Tim3DshotBackend final : public AbsEscBackend, public AbsEscRequester
{
  public:
    /** @brief Constructor; nothing is touched */
    Tim3DshotBackend() = default;

    /** @brief Never destroyed: lives as long as the program */
    ~Tim3DshotBackend() = default;

    Tim3DshotBackend(const Tim3DshotBackend &) = delete;
    Tim3DshotBackend(Tim3DshotBackend &&) = delete;
    Tim3DshotBackend &operator=(const Tim3DshotBackend &) = delete;
    Tim3DshotBackend &operator=(Tim3DshotBackend &&) = delete;

  public:
    /**
     * @brief Set up the timers, the pins and the stream, and start to send stops
     * @note Once the clocks of the chip are set. Called once.
     * @return OK; BUSY when a backend, this one or another, is started; NO_OUTPUT when the timers
     *         of APB1 are not at 84 MHz, the clock the bits are counted at
     */
    [[nodiscard]] StartResult start() override;

    /**
     * @brief Encode the commands, and send them at once, or at the end of the frame that runs
     * @note From one thread, once start() returned OK.
     * @param commands One command per output, each from 0 to 1
     * @return OK, or FAILED when a frame was late or cut by an error of the DMA since the last call
     */
    [[nodiscard]] SendResult send(const EscCommands &commands) override;

    /**
     * @brief Tells how many times the commands stopped, and the motors with them
     * @return The count since start()
     */
    [[nodiscard]] std::uint32_t silences() const override;

    /**
     * @brief Ask an output for its telemetry, in the next frame that leaves, and in that one only
     * @note From any thread, never from an interrupt; never waits.
     * @param output The output, from 0 to ESC_OUTPUTS - 1, checked with an assertion
     */
    void request(std::size_t output) override;

    /**
     * @brief Tells how many frames were cut because they still ran at the next beat
     * @note From a thread, never from an interrupt.
     * @return The count since start()
     */
    [[nodiscard]] std::uint32_t lateFrames() const;

    /**
     * @brief Tells how many frames were cut by an error of the DMA
     * @note From a thread, never from an interrupt.
     * @return The count since start()
     */
    [[nodiscard]] std::uint32_t dmaErrors() const;

    /** @brief Handle the interrupt of the stream: a frame has ended, or an error cut it */
    void onDmaInterrupt();

    /** @brief Handle the interrupt of TIM6: the beat */
    void onBeatInterrupt();

  private:
    /** @brief Get the burst of a frame; the stops for NONE */
    DshotBurst &burstOf(DshotPacer::Frame frame);

    /**
     * @brief Start a frame, and the time to the next beat with it; a frame still running is cut
     * @note In a critical section, or in one of the two interrupts.
     * @param frame The frame; nothing is done for NONE
     */
    void startFrame(DshotPacer::Frame frame);

  private:
    // The three bursts of the frames. Besides the writer of each, m_request changes two slots of
    // any of them: when its frame starts, and back once that frame is over.
    DshotBurst m_stops{};  ///< Written by start()
    DshotBurst m_first{};  ///< Written by send(), when m_pacer gives it
    DshotBurst m_second{}; ///< Written by send(), when m_pacer gives it

    DshotPacer m_pacer;           ///< Guarded by a critical section, as the two below
    DshotRequest m_request;       ///< The telemetry request: set as a frame leaves, then taken back
    std::uint32_t m_dmaErrors{0}; ///< The frames cut by an error of the DMA
    std::uint32_t m_lostFrames{0}; ///< The late frames and the errors, at the last send()
};

} // namespace quadrille::esc
