#pragma once

#include "rc/models/rc_backend_counters.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"

#include <cstdint>

namespace quadrille::rc
{

/** @brief A source of radio frames: it starts a line, then gives the frames it decoded */
class AbsRcBackend
{
  public:
    /** @brief The outcome of start() */
    enum class StartResult : std::uint8_t
    {
        OK,
        NO_LINE ///< The line did not start
    };

    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsRcBackend() = default;

    /**
     * @brief Starts the line
     * @note Called once.
     * @param listener Told of the bytes, the frames and the frames dropped; it must outlive the
     *        backend
     * @return OK, or NO_LINE if the line did not start
     */
    [[nodiscard]] virtual StartResult start(AbsRcBackendListener &listener) = 0;

    /**
     * @brief Decodes the bytes received since the last call
     * @note Called in the thread of rc, and only once start() returned OK: onFrame() is called
     *       for each valid frame, onFrameDropped() for each frame with a wrong checksum,
     *       onSourceChanged() before the first frame of another radio.
     */
    virtual void take() = 0;

    /**
     * @brief Tells what the backend counted since the power-up
     * @note Called from the thread of rc.
     */
    [[nodiscard]] virtual RcBackendCounters counters() const = 0;
};

} // namespace quadrille::rc
