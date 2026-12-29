#include "esc/services/esc_report_line.hpp"

#include "esc/models/esc_answer_counts.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/models/esc_report.hpp"
#include "esc/services/abs_esc_requester.hpp"
#include "esc/types/esc_answer.hpp"
#include "esc/utilities/esc_answer_decoder.hpp"
#include "uart/services/abs_uart_port.hpp"
#include "uart/utilities/ring_read.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <span>

namespace quadrille::esc
{

EscReportLine::EscReportLine(uart::AbsUartPort &port, AbsEscRequester &requester)
    : m_port(port),
      m_requester(requester)
{
}

EscReportLine::StartResult EscReportLine::start()
{
    if (m_port.start(*this) != uart::AbsUartPort::StartResult::OK)
    {
        return StartResult::NO_LINE;
    }
    m_isStarted = true;
    return StartResult::OK;
}

void EscReportLine::turn()
{
    if (!m_isStarted)
    {
        return;
    }

    // Taken even before the first request, to throw away what came with no request.
    std::size_t size{0};
    const DecodedEscAnswer decoded = takeAnswer(size);
    const std::size_t next = m_asked.has_value() ? (*m_asked + 1) % ESC_OUTPUTS : 0;
    {
        const std::lock_guard lock{m_mutex};
        if (m_asked.has_value())
        {
            keep(*m_asked, decoded, size);
        }
        ++m_counts.at(next).requests;
    }
    m_asked = next;
    m_requester.request(next);
}

EscReports EscReportLine::reports() const
{
    const std::lock_guard lock{m_mutex};
    return m_reports;
}

EscCounts EscReportLine::counts() const
{
    const std::lock_guard lock{m_mutex};
    return m_counts;
}

void EscReportLine::onReceivedFromInterrupt()
{
}

DecodedEscAnswer EscReportLine::takeAnswer(std::size_t &size)
{
    const uart::ring::Pieces pieces = m_port.takeReceived();
    size = pieces.first.size() + pieces.second.size();
    if (size > ESC_ANSWER_SIZE)
    {
        return {.answer = EscAnswer::WRONG_SIZE};
    }
    std::array<std::uint8_t, ESC_ANSWER_SIZE> bytes{};
    auto *const end = std::ranges::copy(pieces.first, bytes.begin()).out;
    std::ranges::copy(pieces.second, end);
    return decodeEscAnswer(std::span{bytes}.first(size));
}

void EscReportLine::keep(std::size_t output, const DecodedEscAnswer &decoded, std::size_t size)
{
    EscAnswerCounts &counts = m_counts.at(output);
    m_reports.at(output).reset();
    switch (decoded.answer)
    {
        case EscAnswer::VALID:
            m_reports.at(output) = decoded.report;
            ++counts.valid;
            break;
        case EscAnswer::NONE:
            ++counts.none;
            break;
        case EscAnswer::WRONG_SIZE:
            ++counts.wrongSize;
            counts.lastWrongSize = size;
            break;
        case EscAnswer::WRONG_CHECKSUM:
            ++counts.wrongChecksum;
            break;
        case EscAnswer::ALL_ZERO:
            ++counts.allZero;
            break;
    }
}

} // namespace quadrille::esc
