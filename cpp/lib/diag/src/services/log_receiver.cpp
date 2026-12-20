#include "diag/services/log_receiver.hpp"

#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/types/take_result.hpp"
#include "diag/constants/log_constants.hpp"
#include "diag/services/ground_log_writer.hpp"
#include "log_line.pb.h"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <iterator>
#include <optional>
#include <span>
#include <string_view>

namespace quadrille::diag
{

namespace
{

    /** @brief The room of a line received: the text of the node, then its end of line */
    constexpr std::size_t LINE_ROOM = LINE_SIZE;

    /** @brief A text received, made one line of the file: the end of line of the node taken
     *         off, an end of line or a carriage return inside it a space, and one end of line
     *         appended */
    class OneLine
    {
      public:
        /** @brief Constructor */
        explicit OneLine(std::string_view text)
        {
            if (text.ends_with('\n'))
            {
                text.remove_suffix(1);
            }
            // One byte is kept for the end of line, which the writer would cut off the line.
            const std::size_t size = std::min(text.size(), LINE_ROOM - 1);
            std::transform(text.begin(),
                           std::next(text.begin(), static_cast<std::ptrdiff_t>(size)),
                           m_line.begin(),
                           [](char character) {
                               return character == '\n' || character == '\r' ? ' ' : character;
                           });
            m_line[size] = '\n';
            m_size = size + 1;
        }

        /** @brief Get the line, its end of line included */
        [[nodiscard]] std::string_view view() const
        {
            return {m_line.data(), m_size};
        }

      private:
        std::array<char, LINE_ROOM> m_line{};
        std::size_t m_size{0};
    };

    /**
     * @brief Add the display offset of a node to a time of its system clock
     * @return The display time; none when the sum does not fit a time, a time that a node
     *         invented, which the file writes as the system time of the line
     */
    std::optional<time::DisplayTime> displayTimeOf(act::os::Clock::duration systemTime,
                                                   act::os::Clock::duration offset)
    {
        act::os::Clock::rep sum = 0;
        if (__builtin_add_overflow(systemTime.count(), offset.count(), &sum))
        {
            return std::nullopt;
        }
        return time::DisplayTime{act::os::Clock::duration{sum}};
    }

} // namespace

LogReceiver::LogReceiver(datalink::DatalinkManager &datalink,
                         GroundLogWriter &writer,
                         std::span<datalink::ReliableReceiveState> streams)
    : m_writer(writer),
      m_datalink(datalink),
      m_lines(datalink.receiveReliable<diag_LogLine, &LogReceiver::onLine>(*this, streams))
{
}

datalink::TakeResult LogReceiver::onLine(datalink::NodeId source, const diag_LogLine &line)
{
    const char *const textEnd = std::ranges::find(line.text, '\0');
    const std::string_view text{
        std::begin(line.text),
        static_cast<std::size_t>(std::distance(std::begin(line.text), textEnd))};
    const act::os::Clock::duration systemTime{line.system_time_us};
    const std::optional<act::os::Clock::duration> offset = m_datalink.displayOffsetOf(source);
    std::optional<time::DisplayTime> displayTime;
    if (offset.has_value())
    {
        displayTime = displayTimeOf(systemTime, *offset);
    }
    const OneLine oneLine{text};
    const std::optional<datalink::NodeType> type = m_datalink.typeOf(source);
    m_writer.writeReceived(type.has_value() ? datalink::nodeTypeName(*type) : "unknown",
                           source,
                           displayTime,
                           systemTime,
                           oneLine.view());
    return datalink::TakeResult::OK;
}

} // namespace quadrille::diag
