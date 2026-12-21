#include "diag/services/ground_log_writer.hpp"

#include "diag/constants/log_constants.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <optional>
#include <string_view>

namespace quadrille::diag
{

namespace
{

    /** @brief The microseconds in a second */
    constexpr std::int64_t MICROSECONDS = 1'000'000;

    /** @brief The digits of the microseconds of a time */
    constexpr std::size_t MICROSECOND_DIGITS = 6;

    /** @brief The hexadecimal digits of an identity */
    constexpr std::size_t ID_DIGITS = 16;

    /** @brief The base of the decimal numbers */
    constexpr int DECIMAL_BASE = 10;

    /** @brief The base of the hexadecimal numbers */
    constexpr int HEXADECIMAL_BASE = 16;

    /** @brief The room of the prefix: a sign, 20 digits, the point, the decimals, the type, the
     *         identity, and the three spaces */
    constexpr std::size_t PREFIX_SIZE =
        1 + 20 + 1 + MICROSECOND_DIGITS + GroundLogWriter::MAX_TYPE_SIZE + ID_DIGITS + 3 + 1;

    /** @brief The room of a line written: the prefix, then the line of the node */
    constexpr std::size_t BUFFER_SIZE = PREFIX_SIZE + LINE_SIZE;

    /**
     * @brief Keep the start of a text
     * @note Not std::string_view::substr(), which may throw: see log_stream.cpp.
     * @param text The text
     * @param size The most bytes kept
     * @return The text, cut at size
     */
    std::string_view truncated(std::string_view text, std::size_t size)
    {
        text.remove_suffix(text.size() - std::min(text.size(), size));
        return text;
    }

    /** @brief A line being built in a buffer */
    class LineBuffer
    {
      public:
        /** @brief Append a text; what does not fit is dropped */
        void append(std::string_view text)
        {
            text = truncated(text, m_buffer.size() - m_size);
            std::ranges::copy(text,
                              std::next(m_buffer.begin(), static_cast<std::ptrdiff_t>(m_size)));
            m_size += text.size();
        }

        /** @brief Append an integer in a base, padded with zeros to a count of digits */
        void appendNumber(std::uint64_t value, int base, std::size_t digits)
        {
            std::array<char, ID_DIGITS + 4> text{};
            const std::to_chars_result result = std::to_chars(std::to_address(text.begin()),
                                                              std::to_address(text.end()),
                                                              value,
                                                              base);
            const auto size = static_cast<std::size_t>(std::distance(text.data(), result.ptr));
            for (std::size_t i = size; i < digits; ++i)
            {
                append("0");
            }
            append({text.data(), size});
        }

        /** @brief Append a duration in seconds, with six decimals */
        void appendSeconds(act::os::Clock::duration time)
        {
            const std::int64_t count = time.count();
            if (count < 0)
            {
                append("-");
            }
            const std::uint64_t micros = count < 0 ? 0 - static_cast<std::uint64_t>(count)
                                                   : static_cast<std::uint64_t>(count);
            appendNumber(micros / MICROSECONDS, DECIMAL_BASE, 1);
            append(".");
            appendNumber(micros % MICROSECONDS, DECIMAL_BASE, MICROSECOND_DIGITS);
        }

        /** @brief Get what was built */
        [[nodiscard]] std::string_view view() const
        {
            return {m_buffer.data(), m_size};
        }

      private:
        std::array<char, BUFFER_SIZE> m_buffer{};
        std::size_t m_size{0};
    };

} // namespace

GroundLogWriter::GroundLogWriter(time::Clocks clocks,
                                 const time::TimeManager &time,
                                 std::string_view selfType,
                                 std::uint64_t selfId,
                                 AbsLogSink &file,
                                 AbsLogSink &console)
    : m_clocks(clocks),
      m_time(time),
      m_selfTypeSize(std::min(selfType.size(), MAX_TYPE_SIZE)),
      m_selfId(selfId),
      m_file(file),
      m_console(console)
{
    std::ranges::copy(truncated(selfType, MAX_TYPE_SIZE), m_selfType.begin());
}

AbsLogSink::StartResult GroundLogWriter::start()
{
    return m_file.start();
}

void GroundLogWriter::write(std::string_view line)
{
    const act::os::Clock::time_point now = m_clocks.system.now();
    writeLine({m_selfType.data(), m_selfTypeSize},
              m_selfId,
              m_time.toDisplayTime(now),
              now.time_since_epoch(),
              line,
              false);
}

void GroundLogWriter::writeReceived(std::string_view nodeType,
                                    std::uint64_t nodeId,
                                    std::optional<time::DisplayTime> displayTime,
                                    act::os::Clock::duration systemTime,
                                    std::string_view line)
{
    writeLine(nodeType, nodeId, displayTime, systemTime, line, true);
}

void GroundLogWriter::writeLine(std::string_view nodeType,
                                std::uint64_t nodeId,
                                std::optional<time::DisplayTime> displayTime,
                                act::os::Clock::duration systemTime,
                                std::string_view line,
                                bool toConsole)
{
    LineBuffer buffer;
    if (displayTime.has_value())
    {
        buffer.appendSeconds(displayTime->time_since_epoch());
    }
    else
    {
        buffer.append("+");
        buffer.appendSeconds(systemTime);
    }
    buffer.append(" ");
    buffer.append(truncated(nodeType, MAX_TYPE_SIZE));
    buffer.append(" ");
    buffer.appendNumber(nodeId, HEXADECIMAL_BASE, ID_DIGITS);
    buffer.append(" ");
    buffer.append(truncated(line, LINE_SIZE));
    m_file.write(buffer.view());
    if (toConsole)
    {
        m_console.write(buffer.view());
    }
}

} // namespace quadrille::diag
