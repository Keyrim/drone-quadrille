#pragma once

#include "esc/constants/esc_timings.hpp"

#include <cstdint>

namespace quadrille::esc
{

/**
 * @brief Decides which frame leaves on the lines, and when; it has no register in it
 *
 * The frames are in three buffers that the owner holds: the stops, ready at all times, and two for
 * the commands. The pacer only names them. A frame that a call returns is a frame started: the
 * owner starts it, and the pacer holds it as running until onFrameEnd().
 *
 * A new command leaves at once, or at the end of the frame that runs; the last one written wins.
 * onBeat() sends it again until the next one, for COMMAND_HOLD at most, then sends the stops.
 *
 * The thread calls beginWrite() and commit(), the interrupts call onFrameEnd() and onBeat(). The
 * pacer takes no lock: the owner masks the interrupts around each call of beginWrite() and of
 * commit(). The buffer itself is written between the two, with the interrupts on.
 */
class DshotPacer
{
  public:
    /** @brief A buffer of frames, or none */
    enum class Frame : std::uint8_t
    {
        NONE,   ///< Nothing to start
        STOPS,  ///< The stops of the four motors
        FIRST,  ///< The first buffer of the commands
        SECOND, ///< The second buffer of the commands
    };

    /** @brief The beat after a new command that ends its hold: COMMAND_HOLD, rounded up */
    static constexpr std::uint32_t HOLD_BEATS{static_cast<std::uint32_t>(
        (COMMAND_HOLD + FRAME_PERIOD - act::os::Clock::duration{1}) / FRAME_PERIOD)};

    /**
     * @brief Take the buffer to write a new command in
     * @details The command that waited, if any, is dropped: it waits no more until commit().
     * @return FIRST or SECOND, never the one on the lines nor the one that onBeat() sends
     */
    [[nodiscard]] Frame beginWrite();

    /**
     * @brief Give the command written in the buffer of beginWrite(); its hold starts
     * @return The frame to start now, NONE when a frame runs: the command then waits for its end
     */
    [[nodiscard]] Frame commit();

    /**
     * @brief The frame that ran has ended
     * @return The command that waited, to start now, or NONE
     */
    [[nodiscard]] Frame onFrameEnd();

    /**
     * @brief FRAME_PERIOD has passed since the last start
     * @details A frame still running is counted late, and a frame is started all the same: the
     *          owner first stops the transfer that runs, and lets no end of the frame it cut reach
     *          onFrameEnd(), which would take it for the end of the new one.
     * @return The frame to start now, never NONE: the command that waits, else the current one, or
     *         the stops once its hold has ended
     */
    [[nodiscard]] Frame onBeat();

    /**
     * @brief The number of commands whose hold ended with no new one
     * @details Written by onBeat(). The thread reads it with the interrupts masked, as it calls
     *          commit(): it is a plain variable, whose old value the compiler may keep otherwise.
     */
    [[nodiscard]] std::uint32_t silences() const;

    /**
     * @brief The number of beats that found a frame still running
     * @details Written by onBeat(), and read by the thread as silences().
     */
    [[nodiscard]] std::uint32_t lateFrames() const;

  private:
    /**
     * @brief Hold a frame as running, and as the one to send again; no command waits any more
     * @param frame The frame, never NONE
     * @return The same frame, for the owner to start
     */
    Frame start(Frame frame);

    Frame m_current{Frame::STOPS}; ///< The one that onBeat() sends again
    Frame m_written{Frame::FIRST}; ///< The buffer of the last beginWrite()
    bool m_isRunning{false};
    bool m_isWaiting{false};  ///< m_written is committed and not started
    std::uint32_t m_beats{0}; ///< The beats of the hold of the current command
    std::uint32_t m_silences{0};
    std::uint32_t m_lateFrames{0};
};

// NOLINTNEXTLINE(*-magic-numbers): the value checked
static_assert(DshotPacer::HOLD_BEATS == 137);

} // namespace quadrille::esc
