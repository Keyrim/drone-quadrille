#include "diag/services/log_stream.hpp"

#include "diag/constants/log_constants.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "time/types/clocks.hpp"

#include <act_foundation/logger/logs_level.hpp>
#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <string_view>

namespace quadrille::diag
{

namespace
{

    using act::foundation::LogsLevel;

    /** @brief Get the name of a level in a line; not LogsLevel::ToString(), which allocates */
    std::string_view levelName(LogsLevel::Enum level)
    {
        switch (level)
        {
            case LogsLevel::TRACE:
                return "TRACE";
            case LogsLevel::DEBG:
                return "DEBUG";
            case LogsLevel::INFO:
                return "INFO";
            case LogsLevel::WARNING:
                return "WARN";
            case LogsLevel::ERR:
                return "ERROR";
            case LogsLevel::FATAL:
                return "FATAL";
            case LogsLevel::NONE:
                break;
        }
        return "NONE";
    }

    /** @brief The microseconds in a second */
    constexpr std::int64_t MICROSECONDS = 1'000'000;

    /** @brief The digits of the microseconds of a time */
    constexpr std::size_t MICROSECOND_DIGITS = 6;

    /** @brief Room for the longest integer written: 20 digits and a sign */
    constexpr std::size_t INTEGER_SIZE = 21;

    /** @brief The base of the numbers written */
    constexpr std::uint64_t DECIMAL_BASE = 10;

    /** @brief 10^FLOAT_DECIMALS: a float is written as an integer count of these parts */
    constexpr std::uint64_t FLOAT_SCALE = [] {
        std::uint64_t scale = 1;
        for (int i = 0; i < FLOAT_DECIMALS; ++i)
        {
            scale *= DECIMAL_BASE;
        }
        return scale;
    }();

    /** @brief The zeros that pad the digits of a number */
    constexpr std::string_view ZEROS{"000000000"};
    static_assert(MICROSECOND_DIGITS <= ZEROS.size() &&
                  static_cast<std::size_t>(FLOAT_DECIMALS) <= ZEROS.size());

    /**
     * @brief Get zeros, to pad digits
     * @note Not std::string_view::substr(), which may throw, and with it pulls abort() and
     *       malloc() into the image of a board.
     * @param count How many; at most the size of ZEROS
     * @return The zeros
     */
    std::string_view zeros(std::size_t count)
    {
        std::string_view padding = ZEROS;
        padding.remove_suffix(ZEROS.size() - count);
        return padding;
    }

    /** @brief The magnitude of the floats written as a limit rather than as a value */
    constexpr double FLOAT_LIMIT = 1e15;

    /**
     * @brief Write an integer in decimal
     * @param value The integer
     * @param buffer The buffer written to
     * @return What was written, in the buffer
     */
    template <typename T>
    std::string_view toText(T value, std::array<char, INTEGER_SIZE> &buffer)
    {
        const std::to_chars_result result =
            std::to_chars(std::to_address(buffer.begin()), std::to_address(buffer.end()), value);
        return {buffer.data(), static_cast<std::size_t>(std::distance(buffer.data(), result.ptr))};
    }

} // namespace

LogStream::LogStream(const Logger &logger, LogsLevel::Enum level)
    : m_logger(logger)
{
    const DiagManager &manager = logger.m_manager;
    m_active = manager.m_started.load(std::memory_order_acquire) && logger.isEnabled(level);
    if (!m_active)
    {
        return;
    }
    appendTime(manager.m_clocks.system.now().time_since_epoch());
    append(" ");
    appendTime(manager.m_clocks.logical.now().time_since_epoch());
    append(" ");
    append(levelName(level));
    append(" ");
    if (logger.parent() != nullptr)
    {
        appendPath(logger);
        append(": ");
    }
}

LogStream::~LogStream()
{
    if (!m_active)
    {
        return;
    }
    // The content holds LINE_SIZE - 1 bytes at most, so the end of line always fits.
    if (m_cut)
    {
        m_line[m_size - 1] = '~';
    }
    m_line[m_size++] = '\n';
    DiagManager &manager = m_logger.m_manager;
    const std::string_view line{m_line.data(), m_size};
    manager.m_sink.write(line);
    const std::size_t added = manager.m_addedCount.load(std::memory_order_acquire);
    for (std::size_t i = 0; i < added; ++i)
    {
        manager.m_added[i]->write(line);
    }
}

LogStream &LogStream::operator<<(const char *text)
{
    return *this << (text == nullptr ? std::string_view{"(null)"} : std::string_view{text});
}

LogStream &LogStream::operator<<(std::string_view text)
{
    if (m_active)
    {
        append(text);
    }
    return *this;
}

LogStream &LogStream::operator<<(char value)
{
    return *this << std::string_view{&value, 1};
}

LogStream &LogStream::operator<<(double value)
{
    if (!m_active)
    {
        return *this;
    }
    if (std::isnan(value))
    {
        return *this << "nan";
    }
    if (std::isinf(value))
    {
        return *this << (value < 0 ? "-inf" : "inf");
    }
    // Past it, the value times 10^FLOAT_DECIMALS no longer holds its units exactly.
    if (std::fabs(value) >= FLOAT_LIMIT)
    {
        return *this << (value < 0 ? "<=-1e15" : ">=1e15");
    }
    const auto scaled = static_cast<std::uint64_t>(std::llround(std::fabs(value) * FLOAT_SCALE));
    if (value < 0 && scaled != 0)
    {
        append("-");
    }
    appendInteger(scaled / FLOAT_SCALE);
    append(".");
    std::array<char, INTEGER_SIZE> buffer{};
    const std::string_view decimals = toText(scaled % FLOAT_SCALE, buffer);
    append(zeros(static_cast<std::size_t>(FLOAT_DECIMALS) - decimals.size()));
    append(decimals);
    return *this;
}

void LogStream::appendInteger(std::int64_t value)
{
    if (m_active)
    {
        std::array<char, INTEGER_SIZE> buffer{};
        append(toText(value, buffer));
    }
}

void LogStream::appendInteger(std::uint64_t value)
{
    if (m_active)
    {
        std::array<char, INTEGER_SIZE> buffer{};
        append(toText(value, buffer));
    }
}

void LogStream::append(std::string_view text)
{
    const std::size_t room = LINE_SIZE - 1 - m_size;
    if (text.size() > room)
    {
        m_cut = true;
        text.remove_suffix(text.size() - room);
    }
    std::ranges::copy(text, std::next(m_line.begin(), static_cast<std::ptrdiff_t>(m_size)));
    m_size += text.size();
}

void LogStream::appendTime(act::os::Clock::duration time)
{
    std::array<char, INTEGER_SIZE> buffer{};
    append(toText(time.count() / MICROSECONDS, buffer));
    append(".");
    const std::string_view micros = toText(time.count() % MICROSECONDS, buffer);
    append(zeros(MICROSECOND_DIGITS - micros.size()));
    append(micros);
}

void LogStream::appendPath(const Logger &logger)
{
    // The names from the root down: the loggers are linked from the leaf up, and the tree is
    // shallow, so each name is found again from the leaf.
    std::size_t depth = 0;
    for (const Logger *named = &logger; named->parent() != nullptr; named = named->parent())
    {
        ++depth;
    }
    for (std::size_t level = depth; level > 0; --level)
    {
        const Logger *named = &logger;
        for (std::size_t up = 1; up < level; ++up)
        {
            named = named->parent();
        }
        if (level != depth)
        {
            append(".");
        }
        append(named->name());
    }
}

} // namespace quadrille::diag
