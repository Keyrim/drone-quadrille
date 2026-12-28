#include "esc/services/esc_manager.hpp"

#include "diag/services/diag_manager.hpp"
#include "esc/constants/esc_timings.hpp"
#include "esc/models/esc_answer_counts.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/models/esc_report.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "esc/services/esc_report_line.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>

namespace quadrille::esc
{

EscManager::EscManager(diag::DiagManager &diag, AbsEscBackend &backend)
    : m_logger(diag.createLogger("esc")),
      m_backend(backend)
{
}

EscManager::EscManager(diag::DiagManager &diag, AbsEscBackend &backend, EscReportLine &line)
    : EscManager(diag, backend)
{
    m_line = &line;
}

bool EscManager::init()
{
    switch (m_backend.start())
    {
        case AbsEscBackend::StartResult::OK:
            return true;
        case AbsEscBackend::StartResult::BUSY:
            m_logger.error() << "not started: the backend is busy";
            return false;
        case AbsEscBackend::StartResult::NO_OUTPUT:
            m_logger.error() << "not started: no output";
            return false;
    }
    return false;
}

EscManager::SendResult EscManager::send(const EscCommands &commands)
{
    const bool wasSilent = followSilences();

    const bool isFinite =
        std::ranges::all_of(commands, [](float command) { return std::isfinite(command); });
    followFaults(isFinite);

    // Stops, unless every command is finite and the commands did not stop.
    EscCommands limited{};
    if (isFinite && !wasSilent)
    {
        std::ranges::transform(commands, limited.begin(), [](float command) {
            return std::clamp(command, 0.0F, 1.0F);
        });
    }

    const bool isSent = m_backend.send(limited) == AbsEscBackend::SendResult::OK;
    followFailures(isSent);

    if (wasSilent)
    {
        return SendResult::SILENT;
    }
    if (!isFinite)
    {
        return SendResult::NOT_FINITE;
    }
    return isSent ? SendResult::OK : SendResult::FAILED;
}

EscManager::StartReportsResult EscManager::startReports()
{
    if (m_line == nullptr)
    {
        m_logger.error() << "reports not started: no telemetry line";
        return StartReportsResult::NO_LINE;
    }
    if (m_line->start() != EscReportLine::StartResult::OK)
    {
        m_logger.error() << "reports not started: the telemetry line is busy";
        return StartReportsResult::NO_LINE;
    }
    return StartReportsResult::OK;
}

void EscManager::turnReports()
{
    if (m_line != nullptr)
    {
        m_line->turn();
    }
}

EscReports EscManager::reports() const
{
    return m_line != nullptr ? m_line->reports() : EscReports{};
}

EscCounts EscManager::answerCounts() const
{
    return m_line != nullptr ? m_line->counts() : EscCounts{};
}

bool EscManager::followSilences()
{
    const std::uint32_t silences = m_backend.silences();
    const bool wasSilent = m_silences.has_value() && *m_silences != silences;
    if (wasSilent)
    {
        const auto hold = std::chrono::duration_cast<std::chrono::milliseconds>(COMMAND_HOLD);
        m_logger.warning() << "no command for " << hold.count() << " ms: the motors were stopped";
    }
    m_silences = silences;
    return wasSilent;
}

void EscManager::followFaults(bool isFinite)
{
    if (!isFinite)
    {
        if (m_faultyCommands == 0)
        {
            m_logger.error() << "command not finite: the motors are stopped";
        }
        ++m_faultyCommands;
    }
    else if (m_faultyCommands != 0)
    {
        m_logger.info() << "commands finite again, faulty ones: " << m_faultyCommands;
        m_faultyCommands = 0;
    }
}

void EscManager::followFailures(bool isSent)
{
    if (!isSent)
    {
        if (m_failedSends == 0)
        {
            m_logger.error() << "send failed: frames were lost, before these commands or theirs";
        }
        ++m_failedSends;
    }
    else if (m_failedSends != 0)
    {
        m_logger.info() << "no frame lost any more, failed sends: " << m_failedSends;
        m_failedSends = 0;
    }
}

} // namespace quadrille::esc
