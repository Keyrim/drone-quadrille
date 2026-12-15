#pragma once

#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/one_of_type_sender.hpp"
#include "diag/services/abs_log_sink.hpp"
#include "log_line.pb.h"

#include <atomic>
#include <cstdint>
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
 * @note Sent through a OneOfTypeSender on the first backend heard. Each line is held in the slots
 *       given until the backend acknowledges it, and the lines held while no backend is heard are
 *       sent once one is. A line that finds the slots full is counted, and the count is reported
 *       by the next line kept: each lost line is reported once, and the report comes before the
 *       next line of the same thread; across threads the order is not kept.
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
     * @param storage One stream and the places of the lines held until the backend acknowledges
     *                them (ReliableSenderBuffers<1, SLOTS>); the places bound the lines held. Must
     *                outlive the sink.
     */
    GroundLogSink(const time::TimeManager &time,
                  datalink::DatalinkManager &datalink,
                  datalink::ReliableSenderStorage storage);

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

    /**
     * @brief Get what the sender of the lines refused or dropped
     * @return The counters, from any thread
     */
    [[nodiscard]] datalink::ReliableCounters counters() const;

  private:
    /** @brief Keep a text for the backend with the system time now; true when it is kept */
    [[nodiscard]] bool send(std::string_view text);

  private:
    const time::TimeManager &m_time;
    datalink::OneOfTypeSender<diag_LogLine> m_lines;
    /** @brief The lines that found the slots full, not reported yet */
    std::atomic<std::uint32_t> m_lost{0};
};

} // namespace quadrille::diag
