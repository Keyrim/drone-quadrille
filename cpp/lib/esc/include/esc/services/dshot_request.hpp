#pragma once

#include "esc/utilities/dshot_frame.hpp"

#include <cstddef>
#include <optional>

namespace quadrille::esc
{

/**
 * @brief Puts a telemetry request in one frame only; it has no register in it
 *
 * ask() keeps an output until the next frame that starts: onStart() sets the request in its burst,
 * and onOver() takes it back once the frame is over, so that the same burst sent again asks
 * nothing. It never starts a frame and never changes the value sent to a motor.
 *
 * The owner calls onStart() before a frame leaves, and onOver() before the pacer is told that the
 * frame ended or that a beat came, so before the burst is written or started again. The class takes
 * no lock: the owner masks the interrupts around its calls, as for DshotPacer.
 */
class DshotRequest
{
  public:
    /**
     * @brief Ask an output for its telemetry, in the next frame that starts
     * @param output The output, from 0 to ESC_OUTPUTS - 1, checked with an assertion; it takes the
     *        place of one that waits
     */
    void ask(std::size_t output);

    /**
     * @brief A frame is about to start: put in it the request that waits, if any
     * @param burst The burst of the frame, held until onOver()
     */
    void onStart(DshotBurst &burst);

    /**
     * @brief The frame that ran is over, or is about to be cut: take its request back
     * @details Nothing is done when it asked nothing.
     */
    void onOver();

  private:
    std::optional<std::size_t> m_waiting; ///< The output to ask in the next frame
    DshotBurst *m_asking{nullptr};        ///< The burst of the frame that asks, if any
    std::size_t m_askedOutput{0};         ///< The output asked in m_asking
};

} // namespace quadrille::esc
