#pragma once

#include "datalink/models/reliable_record_slot.hpp"
#include "datalink/services/ground_sender.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "log_line.pb.h"

#include <atomic>
#include <cstdint>
#include <span>
#include <string_view>

namespace quadrille::time
{
class TimeManager;
} // namespace quadrille::time

namespace quadrille::datalink
{
class DatalinkManager;
} // namespace quadrille::datalink

namespace quadrille::diag
{

/**
 * @brief A sink that sends each line to the backend, through the reliable delivery of datalink, to
 *        be written in its log
 * @note Each line is held in the slots given until the backend acknowledges it, and the lines
 *       held while no backend is heard are sent once one is. A line that finds the slots full is
 *       counted, and the count is reported by the next line kept: each lost line is reported
 *       once, and the report comes before the next line of the same thread; across threads the
 *       order is not kept.
 * @note Made and added to DiagManager once datalink is started. It logs nothing: a log here
 *       would come back to it. Callable from any thread, the thread of datalink included, which
 *       releases its lock around its logs; never from an interrupt.
 * @note Not destroyed while its manager is started: the thread of datalink sends its lines.
 */
class GroundLogSink : public AbsLogSink
{
  public:
    /**
     * @brief Constructor
     * @param time The time, for the system time of each line; must outlive the sink
     * @param datalink Where the lines are sent; must outlive the sink
     * @param slots The places of the lines held until the backend acknowledges them; their
     *              number bounds the lines held. Must outlive the sink.
     */
    GroundLogSink(const time::TimeManager &time,
                  datalink::DatalinkManager &datalink,
                  std::span<datalink::ReliableRecordSlot> slots);

  public:
    /**
     * @brief Nothing to open
     * @return OK
     */
    [[nodiscard]] StartResult start() override;

    /**
     * @brief Keep a line for the backend, after the report of the lines lost, if any
     * @param line The line, its end of line included; at most LINE_SIZE bytes
     */
    void write(std::string_view line) override;

  private:
    /** @brief Keep a text for the backend with the system time now; true when it is kept */
    [[nodiscard]] bool send(std::string_view text);

  private:
    const time::TimeManager &m_time;
    datalink::GroundSender<diag_LogLine> m_lines;
    /** @brief The lines that found the slots full, not reported yet */
    std::atomic<std::uint32_t> m_lost{0};
};

} // namespace quadrille::diag
