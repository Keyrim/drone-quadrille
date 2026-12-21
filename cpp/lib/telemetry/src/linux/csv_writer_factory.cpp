#include "telemetry/linux/csv_writer_factory.hpp"

#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/csv_telemetry_writer.hpp"

#include <filesystem>
#include <memory>
#include <utility>

namespace quadrille::telemetry
{

CsvWriterFactory::CsvWriterFactory(diag::DiagManager &diag, std::filesystem::path folder)
    : m_diag(diag),
      m_folder(std::move(folder))
{
}

std::unique_ptr<AbsTelemetryWriter> CsvWriterFactory::make()
{
    return std::make_unique<CsvTelemetryWriter>(m_diag, m_folder);
}

} // namespace quadrille::telemetry
