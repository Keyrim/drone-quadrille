#pragma once

#include "diag/constants/log_constants.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

namespace quadrille::time
{
class TimeManager;
} // namespace quadrille::time

namespace quadrille::diag
{

/**
 * @brief The log of the ground: the lines of every node, each with a prefix that tells when and
 *        who, written to a file, and the lines of the other nodes to the console too
 * @note A line is the prefix then the line as its node wrote it, written to each sink in one
 *       call: `<display time> <type> <id> <line>`. The display time is in Unix seconds with six
 *       decimals; with none, `+` then the system time of the node. The id is 16 lowercase
 *       hexadecimal digits. The line of the node is never parsed. As a sink of DiagManager, it
 *       writes the lines of this node. Callable from any thread.
 */
class GroundLogWriter : public AbsLogSink
{
  public:
    /** @brief The longest type name written: a longer one is cut */
    static constexpr std::size_t MAX_TYPE_SIZE = 24;

    /**
     * @brief Constructor
     * @param clocks The clocks, the system one for the time of the lines of this node; must
     *               outlive the writer
     * @param time The display time of the lines of this node; must outlive the writer
     * @param selfType The type name of this node, written for its lines; copied
     * @param selfId The identity of this node
     * @param file The file of the log; must outlive the writer
     * @param console The console, where the lines of the other nodes are shown too; must outlive
     *        the writer
     */
    GroundLogWriter(time::Clocks clocks,
                    const time::TimeManager &time,
                    std::string_view selfType,
                    std::uint64_t selfId,
                    AbsLogSink &file,
                    AbsLogSink &console);

  public:
    /**
     * @brief Start the file; the console is started by its owner
     * @return The result of the file
     */
    [[nodiscard]] StartResult start() override;

    /**
     * @brief Write a line of this node, to the file only
     * @param line The line, its end of line included; the display time of the prefix is now
     */
    void write(std::string_view line) override;

    /**
     * @brief Write a line of another node, to the file and to the console
     * @param nodeType The type name of the node; cut at MAX_TYPE_SIZE
     * @param nodeId The identity of the node
     * @param displayTime When the line was written, if the node told; none otherwise
     * @param systemTime The system clock of the node when the line was written
     * @param line The line, its end of line included
     */
    void writeReceived(std::string_view nodeType,
                       std::uint64_t nodeId,
                       std::optional<time::DisplayTime> displayTime,
                       act::os::Clock::duration systemTime,
                       std::string_view line);

  private:
    /** @brief Write a line to the file, and to the console too when asked */
    void writeLine(std::string_view nodeType,
                   std::uint64_t nodeId,
                   std::optional<time::DisplayTime> displayTime,
                   act::os::Clock::duration systemTime,
                   std::string_view line,
                   bool toConsole);

  private:
    time::Clocks m_clocks;
    const time::TimeManager &m_time;
    std::array<char, MAX_TYPE_SIZE> m_selfType{};
    std::size_t m_selfTypeSize;
    std::uint64_t m_selfId;
    AbsLogSink &m_file;
    AbsLogSink &m_console;
};

} // namespace quadrille::diag
