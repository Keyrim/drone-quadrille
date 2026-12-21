#include "check_writer_factory.hpp"

#include "check_verdict.hpp"
#include "check_writer.hpp"

#include "diag/services/diag_manager.hpp"
#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/csv_telemetry_writer.hpp"

#include <filesystem>
#include <memory>
#include <optional>
#include <utility>

namespace quadrille::telemetry
{

CheckWriterFactory::CheckWriterFactory(CheckVerdict &verdict,
                                       diag::DiagManager &diag,
                                       std::optional<std::filesystem::path> csvFolder)
    : m_verdict(verdict),
      m_diag(diag),
      m_csvFolder(std::move(csvFolder))
{
}

std::unique_ptr<AbsTelemetryWriter> CheckWriterFactory::make()
{
    std::unique_ptr<AbsTelemetryWriter> file;
    if (m_csvFolder.has_value())
    {
        file = std::make_unique<CsvTelemetryWriter>(m_diag, *m_csvFolder);
    }
    return std::make_unique<CheckWriter>(m_verdict, std::move(file));
}

} // namespace quadrille::telemetry
