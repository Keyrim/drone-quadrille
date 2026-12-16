#pragma once

#include "telemetry/linux/abs_telemetry_writer_factory.hpp"

#include <filesystem>
#include <memory>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::telemetry
{

/** @brief Makes the CSV writer of each start, all in one folder */
class CsvWriterFactory final : public AbsTelemetryWriterFactory
{
  public:
    /**
     * @brief Constructor
     * @param diag The logs of the writers; must outlive the factory and the writers
     * @param folder Where the files go; made when missing
     */
    CsvWriterFactory(diag::DiagManager &diag, std::filesystem::path folder);

    /** @copydoc AbsTelemetryWriterFactory::make() */
    [[nodiscard]] std::unique_ptr<AbsTelemetryWriter> make() override;

  private:
    diag::DiagManager &m_diag;
    std::filesystem::path m_folder;
};

} // namespace quadrille::telemetry
