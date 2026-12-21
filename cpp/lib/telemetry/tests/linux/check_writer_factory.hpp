#pragma once

#include "check_verdict.hpp"

#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/abs_telemetry_writer_factory.hpp"

#include <filesystem>
#include <memory>
#include <optional>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::telemetry
{

/** @brief Makes the writers of the ground of the checks, CheckWriter: each gives every call to the
 *         verdict, and to a CSV file when a folder is given */
class CheckWriterFactory final : public AbsTelemetryWriterFactory
{
  public:
    /**
     * @brief Constructor
     * @param verdict The verdict every writer gives its calls to; must outlive the writers
     * @param diag The logs of the CSV writers; must outlive the writers
     * @param csvFolder Where the CSV files go, made when missing; none for no file
     */
    CheckWriterFactory(CheckVerdict &verdict,
                       diag::DiagManager &diag,
                       std::optional<std::filesystem::path> csvFolder);

    /** @copydoc AbsTelemetryWriterFactory::make() */
    [[nodiscard]] std::unique_ptr<AbsTelemetryWriter> make() override;

  private:
    CheckVerdict &m_verdict;
    diag::DiagManager &m_diag;
    std::optional<std::filesystem::path> m_csvFolder; ///< None: no file
};

} // namespace quadrille::telemetry
