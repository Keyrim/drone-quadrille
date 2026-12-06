#include "diag/services/log_stream.hpp"

#include "diag/constants/log_constants.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_foundation/logger/logs_level.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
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

    /** @brief The zeros that pad the microseconds of a time to six digits */
    constexpr std::string_view MICROSECOND_ZEROS{"000000"};

    /** @brief Room for the longest integer written: 20 digits and a sign */
    constexpr std::size_t INTEGER_SIZE = 21;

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
    appendTime(manager.m_time.now<time::SystemClock>().time_since_epoch());
    append(" ");
    appendTime(manager.m_time.now<time::LogicalClock>().time_since_epoch());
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
        m_line.at(m_size - 1) = '~';
    }
    m_line.at(m_size++) = '\n';
    m_logger.m_manager.m_sink.write({m_line.data(), m_size});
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

void LogStream::append(std::string_view text)
{
    const std::size_t room = LINE_SIZE - 1 - m_size;
    if (text.size() > room)
    {
        m_cut = true;
        text = text.substr(0, room);
    }
    std::ranges::copy(text, std::next(m_line.begin(), static_cast<std::ptrdiff_t>(m_size)));
    m_size += text.size();
}

void LogStream::appendTime(time::Duration time)
{
    std::array<char, INTEGER_SIZE> buffer{};
    append(toText(time.count() / MICROSECONDS, buffer));
    append(".");
    const std::string_view micros = toText(time.count() % MICROSECONDS, buffer);
    append(MICROSECOND_ZEROS.substr(micros.size()));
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
