#pragma once

#include "diag/services/logger.hpp"
#include "esc/models/esc_answer_counts.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/models/esc_report.hpp"
#include "esc/services/esc_report_line.hpp"

#include <act_foundation/services/abs_manager.hpp>

#include <cstdint>
#include <optional>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::esc
{

class AbsEscBackend;

/**
 * @brief The ESC: a backend started, the commands of the four motors limited and given to it, what
 *        fails counted and logged; with a telemetry line, the reports of the four outputs
 * @note After a silence of the backend, the commands of the next send() are not given: stops are
 *       sent in their place, once, and SILENT is returned.
 * @note A run of failures, and a run of faulty commands, are each logged when they start and when
 *       they end, with their count, never at each send().
 * @note The manager has no thread. turnReports() and send() may be called from two threads: they
 *       share no member that changes, and the request of the line is safe from any thread
 *       (AbsEscRequester), beside the send() of a backend that takes it.
 */
class EscManager : public act::foundation::AbsManager
{
  public:
    /** @brief The outcome of send() */
    enum class SendResult : std::uint8_t
    {
        OK,
        NOT_FINITE, ///< A command was a NaN or an infinity: the four motors are stopped
        FAILED,     ///< That of the backend: frames before these commands, or theirs, were lost
        /** @brief No command came for COMMAND_HOLD before these: the motors were stopped, and stops
         *         are sent in the place of these commands */
        SILENT
    };

    /** @brief The outcome of startReports() */
    enum class StartReportsResult : std::uint8_t
    {
        OK,
        NO_LINE ///< No telemetry line was given, or its line did not start
    };

  public:
    /**
     * @brief Constructor of a manager with no telemetry line: it has no report
     * @param diag The logs; must outlive the manager
     * @param backend What carries the commands; must outlive the manager
     */
    EscManager(diag::DiagManager &diag, AbsEscBackend &backend);

    /**
     * @brief Constructor of a manager with a telemetry line
     * @param diag The logs; must outlive the manager
     * @param backend What carries the commands; must outlive the manager
     * @param line The telemetry line, not started, whose requests go to this backend; must outlive
     *        the manager
     */
    EscManager(diag::DiagManager &diag, AbsEscBackend &backend, EscReportLine &line);

    /** @brief Nothing special */
    ~EscManager() override = default;

    EscManager(const EscManager &) = delete;
    EscManager(EscManager &&) = delete;
    EscManager &operator=(const EscManager &) = delete;
    EscManager &operator=(EscManager &&) = delete;

  public:
    /**
     * @brief Start the backend: the motors are stopped until the first send()
     * @note Called once.
     * @return false when the backend did not start, the reason logged; else true
     */
    bool init() override;

    /**
     * @brief Send the commands of the four motors; never waits
     * @note From one thread, once init() succeeded. A silence of the backend since the last call
     *       is logged, and these commands are stops.
     * @param commands One command per motor, limited to 0 to 1; if one is not finite, the four
     *        motors are stopped
     * @return OK, NOT_FINITE, FAILED or SILENT; SILENT comes before the two others, and
     *         NOT_FINITE before FAILED
     */
    [[nodiscard]] SendResult send(const EscCommands &commands);

    /**
     * @brief Start the telemetry line, apart from init(): the motors run without it
     * @note Called once, once init() succeeded, before the first turnReports().
     * @return OK, or NO_LINE, the reason logged
     */
    [[nodiscard]] StartReportsResult startReports();

    /**
     * @brief Make a turn of the reports: judge the answer of the output asked at the last turn, and
     *        ask the next one; never waits
     * @note From one thread, every 25 ms. Does nothing with no line started.
     */
    void turnReports();

    /**
     * @brief The last report of each output
     * @note From any thread; the four are of the same moment.
     * @return One report per output, none for an output with no answer kept; none at all with no
     *         line
     */
    [[nodiscard]] EscReports reports() const;

    /**
     * @brief The requests of telemetry and their answers counted
     * @note From any thread; the four are of the same moment.
     * @return The counts of each output; at 0 with no line
     */
    [[nodiscard]] EscCounts answerCounts() const;

  private:
    /**
     * @brief Log a silence of the backend since the last send()
     * @return true if there was one
     */
    [[nodiscard]] bool followSilences();

    /**
     * @brief Count the run of faulty commands, and log its start and its end
     * @param isFinite Whether the commands of this call are all finite
     */
    void followFaults(bool isFinite);

    /**
     * @brief Count the run of failures of the backend, and log its start and its end
     * @param isSent Whether the backend lost no frame, before the commands of this call nor theirs
     */
    void followFailures(bool isSent);

  private:
    diag::Logger m_logger;
    AbsEscBackend &m_backend;
    /** @brief The telemetry line; null with none. Set at construction only */
    EscReportLine *m_line{nullptr};

    /** @brief The silences of the backend at the last send(); none before the first */
    std::optional<std::uint32_t> m_silences;
    std::uint32_t m_faultyCommands{0}; ///< The length of the run of faulty commands
    std::uint32_t m_failedSends{0};    ///< The length of the run of failures
};

} // namespace quadrille::esc
