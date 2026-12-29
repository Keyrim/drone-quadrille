#pragma once

#include "esc/models/esc_answer_counts.hpp"
#include "esc/models/esc_report.hpp"
#include "esc/utilities/esc_answer_decoder.hpp"
#include "uart/services/abs_uart_listener.hpp"
#include "uart/services/abs_uart_port.hpp"

#include <act_os/mutex.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::esc
{

class AbsEscRequester;

/**
 * @brief The line of the telemetry of the ESC: it asks one output at a time, judges the answer, and
 *        keeps one report and the counts per output
 * @details The line carries no number of output: the bytes received between two turns are the
 *          answer of the output asked at the first one. An answer dropped empties the report of its
 *          output. It logs nothing: its counts tell what was dropped.
 */
class EscReportLine final : private uart::AbsUartListener
{
  public:
    /** @brief The outcome of start() */
    enum class StartResult : std::uint8_t
    {
        OK,
        NO_LINE ///< The port did not start
    };

    /** @brief The baud rate of the ESC, 8N1; the port is made with it */
    static constexpr std::uint32_t BAUD{115200};
    /**
     * @brief The size of the receive ring the port is made with
     * @details It is more than what 115200 baud can bring between two turns of 25 ms, 288 bytes, so
     *          that the size of an answer is never the rest of a lap. A turn later than 44 ms on a
     *          line that never stops would lap it.
     */
    static constexpr std::size_t RECEIVE_RING_SIZE{512};

  public:
    /**
     * @brief Makes a line over a port
     * @param port The port, made for BAUD and RECEIVE_RING_SIZE; it must outlive the line
     * @param requester What asks an output for its telemetry; it must outlive the line
     */
    EscReportLine(uart::AbsUartPort &port, AbsEscRequester &requester);

    ~EscReportLine() = default;

    EscReportLine(const EscReportLine &) = delete;
    EscReportLine(EscReportLine &&) = delete;
    EscReportLine &operator=(const EscReportLine &) = delete;
    EscReportLine &operator=(EscReportLine &&) = delete;

  public:
    /**
     * @brief Starts the port
     * @note Called once, before the first turn().
     * @return OK, or NO_LINE if the port did not start
     */
    [[nodiscard]] StartResult start();

    /**
     * @brief Judges the bytes received since the last turn as the answer of the output asked then,
     *        and asks the next output
     * @details The bytes received before the first request are thrown away. Does nothing on a line
     *          not started.
     * @note From one thread; never waits for the answer. The time between two turns is the time the
     *       ESC has to answer.
     */
    void turn();

    /**
     * @brief The last report of each output
     * @note From any thread; the four are of the same moment.
     * @return One report per output, none for an output with no answer kept
     */
    [[nodiscard]] EscReports reports() const;

    /**
     * @brief The requests and the answers counted
     * @note From any thread; the four are of the same moment.
     * @return The counts of each output
     */
    [[nodiscard]] EscCounts counts() const;

  private:
    /** @brief Nothing to do, from the interrupt of the port: turn() reads the ring */
    void onReceivedFromInterrupt() override;

    /**
     * @brief Takes the bytes of the ring, and judges them as one answer
     * @param size Filled with how many bytes were taken
     * @return The answer as judged
     */
    [[nodiscard]] DecodedEscAnswer takeAnswer(std::size_t &size);

    /**
     * @brief Keeps the report of an answer and counts it
     * @note The mutex is held.
     * @param output The output that was asked
     * @param decoded The answer as judged
     * @param size How many bytes it had
     */
    void keep(std::size_t output, const DecodedEscAnswer &decoded, std::size_t size);

  private:
    uart::AbsUartPort &m_port;
    AbsEscRequester &m_requester;
    bool m_isStarted{false};
    std::optional<std::size_t> m_asked; ///< The output of the last request; of turn() only

    mutable act::os::Mutex m_mutex; ///< Guards the reports and the counts
    EscReports m_reports{};
    EscCounts m_counts{};
};

} // namespace quadrille::esc
