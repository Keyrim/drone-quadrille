#pragma once

#include "diag/constants/log_constants.hpp"
#include "time/types/clocks.hpp"

#include <act_foundation/logger/logs_level.hpp>

#include <array>
#include <cstddef>
#include <string_view>

namespace quadrille::diag
{

class Logger;

/**
 * @brief One log being written: its line is built in a buffer of the stream, and written to the
 *        sink, in one call, when the stream is destroyed, at the end of the statement
 * @note Made by Logger, never by hand: `m_log.warning() << "read failed: " << code;`. A log below
 *       the level in force of its logger, or made before DiagManager::init() succeeded, writes
 *       nothing. A line longer than LINE_SIZE is cut, and ends with `~`.
 */
class LogStream
{
  public:
    /**
     * @brief Start a log: read both times and write the start of the line, when the log is
     *        written
     * @param logger The logger the log is written by; must outlive the stream
     * @param level The level of the log
     */
    LogStream(const Logger &logger, act::foundation::LogsLevel::Enum level);

    /** @brief Write the line, when the log is written */
    ~LogStream();

    LogStream(const LogStream &) = delete;
    LogStream(LogStream &&) = delete;
    LogStream &operator=(const LogStream &) = delete;
    LogStream &operator=(LogStream &&) = delete;

  public:
    /**
     * @brief Append a text
     * @param text The text, ended by a null character; nullptr writes `(null)`
     * @return This stream
     */
    LogStream &operator<<(const char *text);

    /**
     * @brief Append a text
     * @param text The text
     * @return This stream
     */
    LogStream &operator<<(std::string_view text);

  private:
    /** @brief Append a text to the line, cutting it when it is full */
    void append(std::string_view text);

    /** @brief Append a time in seconds, with six decimals */
    void appendTime(time::Duration time);

    /** @brief Append the path of a logger: the names from the root, joined by '.' */
    void appendPath(const Logger &logger);

  private:
    const Logger &m_logger;
    std::array<char, LINE_SIZE> m_line{};
    std::size_t m_size{0};
    bool m_active{false};
    bool m_cut{false};
};

} // namespace quadrille::diag
