#include "check_writer.hpp"

#include "check_verdict.hpp"

#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"

#include <cstdint>
#include <memory>
#include <span>
#include <utility>

namespace quadrille::telemetry
{

CheckWriter::CheckWriter(CheckVerdict &verdict, std::unique_ptr<AbsTelemetryWriter> file)
    : m_verdict(verdict),
      m_file(std::move(file))
{
}

AbsTelemetryWriter::WriteResult CheckWriter::open(const StartInfo &start)
{
    const WriteResult verdict = m_verdict.open(start);
    const WriteResult file = m_file != nullptr ? m_file->open(start) : WriteResult::OK;
    return verdict == WriteResult::OK && file == WriteResult::OK ? WriteResult::OK
                                                                 : WriteResult::FAILED;
}

void CheckWriter::onConfig(std::uint32_t config, std::span<const std::uint16_t> appliedHz)
{
    m_verdict.onConfig(config, appliedHz);
    if (m_file != nullptr)
    {
        m_file->onConfig(config, appliedHz);
    }
}

AbsTelemetryWriter::WriteResult CheckWriter::write(const GroundRow &row)
{
    const WriteResult verdict = m_verdict.write(row);
    const WriteResult file = m_file != nullptr ? m_file->write(row) : WriteResult::OK;
    return verdict == WriteResult::OK && file == WriteResult::OK ? WriteResult::OK
                                                                 : WriteResult::FAILED;
}

void CheckWriter::close()
{
    m_verdict.close();
    if (m_file != nullptr)
    {
        m_file->close();
    }
}

} // namespace quadrille::telemetry
