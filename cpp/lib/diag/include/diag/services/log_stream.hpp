#pragma once

#include "diag/constants/log_constants.hpp"

#include <act_foundation/logger/logs_level.hpp>
#include <act_os/clock.hpp>

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <type_traits>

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

    /**
     * @brief Append a character, as itself
     * @param value The character
     * @return This stream
     */
    LogStream &operator<<(char value);

    /**
     * @brief Append a bool, as `true` or `false`
     * @note A bool only: a pointer, which would convert to it, does not compile.
     * @param value The bool
     * @return This stream
     */
    template <std::same_as<bool> T>
    LogStream &operator<<(T value)
    {
        return *this << (value ? std::string_view{"true"} : std::string_view{"false"});
    }

    /**
     * @brief Append an integer, in decimal
     * @note An enum is written by its caller, cast to its integer.
     * @param value The integer
     * @return This stream
     */
    template <std::integral T>
        requires(!std::same_as<T, bool> && !std::same_as<T, char>)
    LogStream &operator<<(T value)
    {
        if constexpr (std::is_signed_v<T>)
        {
            appendInteger(static_cast<std::int64_t>(value));
        }
        else
        {
            appendInteger(static_cast<std::uint64_t>(value));
        }
        return *this;
    }

    /**
     * @brief Append a float, with FLOAT_DECIMALS decimals, rounded
     * @note A float promotes to it. NaN and the infinities are written `nan`, `inf`, `-inf`;
     *       a value too large for its units to be exact, `>=1e15` or `<=-1e15`.
     * @param value The float
     * @return This stream
     */
    LogStream &operator<<(double value);

  private:
    /** @brief Append a signed integer, in decimal */
    void appendInteger(std::int64_t value);

    /** @brief Append an unsigned integer, in decimal */
    void appendInteger(std::uint64_t value);

    /** @brief Append a text to the line, cutting it when it is full */
    void append(std::string_view text);

    /** @brief Append a time in seconds, with six decimals */
    void appendTime(act::os::Clock::duration time);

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
