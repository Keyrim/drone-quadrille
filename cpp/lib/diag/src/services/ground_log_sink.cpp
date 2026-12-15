#include "diag/services/ground_log_sink.hpp"

#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/constants/log_constants.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "diag/services/log_line_message.hpp" // IWYU pragma: keep
#include "log_line.pb.h"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <string_view>

namespace quadrille::diag
{

// the .options file of the proto sets the size of text: a line and its nul must fit
static_assert(sizeof(diag_LogLine::text) == LINE_SIZE + 1,
              "log_line.options max_size must be LINE_SIZE + 1");

namespace
{

    /** @brief The report of the lines lost: its start, then the count, then its end */
    constexpr std::string_view LOST_START = "WARN diag: ";
    constexpr std::string_view LOST_END = " log lines lost\n";

    /** @brief The digits of a count of lines lost, a 32 bits unsigned */
    constexpr std::size_t COUNT_DIGITS = 10;

} // namespace

GroundLogSink::GroundLogSink(const time::TimeManager &time,
                             datalink::DatalinkManager &datalink,
                             datalink::ReliableSenderStorage storage)
    : m_time(time),
      m_lines(datalink, datalink::NodeType::BACKEND, storage)
{
}

AbsLogSink::StartResult GroundLogSink::start()
{
    return StartResult::OK;
}

void GroundLogSink::write(std::string_view line)
{
    // The count is taken, so that a lost line is reported once, whatever the threads. A line that
    // gets any answer but OK (the slots full, say) is lost; a LogLine is never too large.
    const std::uint32_t lost = m_lost.exchange(0);
    if (lost != 0)
    {
        std::array<char, LOST_START.size() + COUNT_DIGITS + LOST_END.size()> report{};
        char *end = std::to_address(report.begin());
        end = std::ranges::copy(LOST_START, end).out;
        end = std::to_chars(end, std::to_address(report.end()), lost).ptr;
        end = std::ranges::copy(LOST_END, end).out;
        if (!send({report.data(), static_cast<std::size_t>(std::distance(report.data(), end))}))
        {
            m_lost.fetch_add(lost);
        }
    }
    if (!send(line))
    {
        m_lost.fetch_add(1);
    }
}

datalink::ReliableCounters GroundLogSink::counters() const
{
    return m_lines.counters();
}

bool GroundLogSink::send(std::string_view text)
{
    diag_LogLine message = diag_LogLine_init_zero;
    message.system_time_us = m_time.now<time::SystemClock>().time_since_epoch().count();
    // text holds LINE_SIZE bytes and the nul: a line is never cut
    const std::string_view kept = text.substr(0, std::min(text.size(), LINE_SIZE));
    std::ranges::copy(kept, std::begin(message.text));
    message.text[kept.size()] = '\0';
    return m_lines.send(message) == datalink::ReliableSendResult::OK;
}

} // namespace quadrille::diag
