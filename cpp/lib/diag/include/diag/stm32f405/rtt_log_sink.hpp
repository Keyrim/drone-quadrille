#pragma once

#include "diag/services/abs_log_sink.hpp"

#include <string_view>

namespace quadrille::diag
{

/**
 * @brief The sink of the flight controller board: SEGGER RTT, a buffer in RAM that the J-Link
 *        reads while the board runs
 * @note Up-buffer 0, in mode NO_BLOCK_SKIP: a line that does not fit in the buffer is dropped,
 *       never waited for.
 */
class RttLogSink : public AbsLogSink
{
  public:
    /**
     * @brief Set up the control block of RTT in RAM, where the J-Link finds it
     * @return OK
     */
    [[nodiscard]] StartResult start() override;

    /**
     * @brief Write a line to up-buffer 0, whole or not at all
     * @param line The line, its end of line included
     */
    void write(std::string_view line) override;
};

} // namespace quadrille::diag
