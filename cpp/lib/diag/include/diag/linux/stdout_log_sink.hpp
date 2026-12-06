#pragma once

#include "diag/services/abs_log_sink.hpp"

#include <string_view>

namespace quadrille::diag
{

/**
 * @brief The sink of the laptop: the standard output of the program, its console
 * @note One write() of POSIX per line, with no buffer of the C library: the lines of two threads
 *       never mix. A standard output that is a pipe nobody empties holds the caller once full.
 */
class StdoutLogSink : public AbsLogSink
{
  public:
    /**
     * @brief Nothing to open: the standard output is there
     * @return OK
     */
    [[nodiscard]] StartResult start() override;

    /**
     * @brief Write a line to the standard output, in one call
     * @param line The line, its end of line included
     */
    void write(std::string_view line) override;
};

} // namespace quadrille::diag
