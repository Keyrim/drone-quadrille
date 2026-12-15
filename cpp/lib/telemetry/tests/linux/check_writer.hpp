#pragma once

#include "check_verdict.hpp"

#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"

#include <cstdint>
#include <memory>
#include <span>

namespace quadrille::telemetry
{

/**
 * @brief The writer of a start on the ground of the checks: gives every call to the verdict, and
 *        to a second writer, the CSV file, when it has one
 * @note Made by CheckWriterFactory, owned by the receiver of telemetry.
 */
class CheckWriter final : public AbsTelemetryWriter
{
  public:
    /**
     * @brief Constructor
     * @param verdict The verdict, which every writer of the check shares; must outlive the writer
     * @param file The writer of the file, owned; nullptr for none
     */
    CheckWriter(CheckVerdict &verdict, std::unique_ptr<AbsTelemetryWriter> file);

  public:
    /**
     * @brief Open the start in the verdict and in the file
     * @param start The start
     * @return OK when both opened, else FAILED
     */
    [[nodiscard]] WriteResult open(const StartInfo &start) override;

    /** @copydoc AbsTelemetryWriter::onConfig() */
    void onConfig(std::uint32_t config, std::span<const std::uint16_t> appliedHz) override;

    /**
     * @brief Write a row to the verdict and to the file
     * @param row The row
     * @return OK when both took it, else FAILED
     */
    [[nodiscard]] WriteResult write(const GroundRow &row) override;

    /** @copydoc AbsTelemetryWriter::close() */
    void close() override;

  private:
    CheckVerdict &m_verdict;
    std::unique_ptr<AbsTelemetryWriter> m_file; ///< nullptr: no file
};

} // namespace quadrille::telemetry
