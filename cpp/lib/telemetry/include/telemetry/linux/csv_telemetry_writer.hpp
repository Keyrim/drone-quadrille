#pragma once

#include "diag/services/logger.hpp"
#include "telemetry/linux/abs_telemetry_writer.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <span>
#include <string>
#include <vector>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::telemetry
{

/**
 * @brief Writes the rows of one start of one drone to a CSV file
 * @note A failure to open the file is logged with its path and its reason.
 *       The file is named `telemetry-<Unix seconds at its opening>-<identity, 16 hex digits>-
 *       <start number, 8 hex digits>.csv`, in the folder. Its first line names the columns:
 *       `time`, `config`, `lost`, then `<path>.<channel> [<unit>]` for each channel of each
 *       group. A line is a row: the time in seconds with 6 decimals, its sign kept; `lost`
 *       empty when 0; the values of a channel, `offset + count * scale`, with the fewest
 *       decimals, up to 6, that make its scale whole; the cells of the groups not in the row
 *       empty. Each cell is escaped by csvField(), and the file is flushed after each line. The
 *       rates of the configurations are not in the file.
 */
class CsvTelemetryWriter final : public AbsTelemetryWriter
{
  public:
    /**
     * @brief Constructor; nothing is made until open()
     * @param diag The logs, which gives the logger `telemetry`; must outlive the writer
     * @param folder Where the file goes; made when missing
     */
    CsvTelemetryWriter(diag::DiagManager &diag, std::filesystem::path folder);

    /** @brief Close the file */
    ~CsvTelemetryWriter() override;

    CsvTelemetryWriter(const CsvTelemetryWriter &) = delete;
    CsvTelemetryWriter(CsvTelemetryWriter &&) = delete;
    CsvTelemetryWriter &operator=(const CsvTelemetryWriter &) = delete;
    CsvTelemetryWriter &operator=(CsvTelemetryWriter &&) = delete;

  public:
    /** @copydoc AbsTelemetryWriter::open() */
    [[nodiscard]] WriteResult open(const StartInfo &start) override;

    /** @copydoc AbsTelemetryWriter::onConfig() */
    void onConfig(std::uint32_t config, std::span<const std::uint16_t> appliedHz) override;

    /** @copydoc AbsTelemetryWriter::write() */
    [[nodiscard]] WriteResult write(const GroundRow &row) override;

    /** @copydoc AbsTelemetryWriter::close() */
    void close() override;

    /**
     * @brief Get the file
     * @return Its path; empty before open()
     */
    [[nodiscard]] const std::filesystem::path &path() const;

  private:
    /** @brief Write a line of values, each escaped; the file flushed @return OK, or FAILED */
    [[nodiscard]] WriteResult writeLine(const std::vector<std::string> &values);

  private:
    diag::Logger m_logger;
    std::filesystem::path m_folder;
    std::filesystem::path m_path;
    std::ofstream m_file;
    std::vector<GroupInfo> m_groups;        ///< The groups of the start
    std::vector<std::size_t> m_firstColumn; ///< The column of the first channel of each group
    std::size_t m_columns{0};               ///< The columns of a line
};

} // namespace quadrille::telemetry
