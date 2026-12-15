#pragma once

#include "telemetry/linux/abs_telemetry_writer_factory.hpp"

#include <filesystem>
#include <memory>

namespace quadrille::telemetry
{

/** @brief Makes the CSV writer of each start, all in one folder */
class CsvWriterFactory final : public AbsTelemetryWriterFactory
{
  public:
    /**
     * @brief Constructor
     * @param folder Where the files go; made when missing
     */
    explicit CsvWriterFactory(std::filesystem::path folder);

    /** @copydoc AbsTelemetryWriterFactory::make() */
    [[nodiscard]] std::unique_ptr<AbsTelemetryWriter> make() override;

  private:
    std::filesystem::path m_folder;
};

} // namespace quadrille::telemetry
