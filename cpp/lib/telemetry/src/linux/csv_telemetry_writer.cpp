#include "telemetry/linux/csv_telemetry_writer.hpp"

#include "diag/services/diag_manager.hpp"
#include "telemetry/linux/csv_field.hpp"
#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"
#include "telemetry/utilities/counts.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <ios>
#include <span>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

namespace quadrille::telemetry
{

namespace
{

    /** @brief The columns before the channels: the time, the configuration and the samples lost */
    constexpr std::size_t FIXED_COLUMNS = 3;

    /** @brief The microseconds in a second */
    constexpr std::uint64_t MICROSECONDS = 1'000'000;

    /**
     * @brief Write a time in seconds, with 6 decimals and its sign
     * @param timeUs The time, in microseconds
     * @return The text: -1500 us is `-0.001500`
     */
    std::string secondsOf(std::int64_t timeUs)
    {
        const bool negative = timeUs < 0;
        // Unsigned: the opposite of the lowest value fits
        const std::uint64_t magnitude = negative
                                            ? std::uint64_t{0} - static_cast<std::uint64_t>(timeUs)
                                            : static_cast<std::uint64_t>(timeUs);
        return std::format("{}{}.{:06}",
                           negative ? "-" : "",
                           magnitude / MICROSECONDS,
                           magnitude % MICROSECONDS);
    }

    /** @brief The most decimals of a cell */
    constexpr int MAX_DECIMALS = 6;

    /** @brief How far from a whole number, relative to itself, a scale may be to count as whole */
    constexpr double WHOLE_TOLERANCE = 1e-4;

    /**
     * @brief The decimals of the cells of a channel: the fewest that make its scale whole
     * @param scale The value of one count
     * @return From 0 to MAX_DECIMALS; MAX_DECIMALS when no fewer make the scale whole
     */
    int decimalsOf(float scale)
    {
        constexpr double TEN = 10.0;
        double scaled = scale;
        for (int decimals = 0; decimals < MAX_DECIMALS; ++decimals)
        {
            if (std::abs(scaled - std::round(scaled)) <= WHOLE_TOLERANCE * std::abs(scaled))
            {
                return decimals;
            }
            scaled *= TEN;
        }
        return MAX_DECIMALS;
    }

    /**
     * @brief Write the value of a cell
     * @param value The value of a channel
     * @param decimals The decimals of the cell
     * @return The text; a value that rounds to 0 has no sign
     */
    std::string cellOf(float value, int decimals)
    {
        std::string text = std::format("{:.{}f}", value, decimals);
        if (text.starts_with('-') && text.find_first_not_of("-0.") == std::string::npos)
        {
            text.erase(0, 1);
        }
        return text;
    }

    /** @brief The name of the file of a start, for a time of the laptop */
    std::string fileNameOf(const StartInfo &start)
    {
        const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(
                                 std::chrono::system_clock::now().time_since_epoch())
                                 .count();
        return std::format("telemetry-{}-{:016x}-{:08x}.csv", seconds, start.drone, start.start);
    }

} // namespace

CsvTelemetryWriter::CsvTelemetryWriter(diag::DiagManager &diag, std::filesystem::path folder)
    : m_logger(diag.createLogger("telemetry")),
      m_folder(std::move(folder))
{
}

CsvTelemetryWriter::~CsvTelemetryWriter()
{
    close();
}

CsvTelemetryWriter::WriteResult CsvTelemetryWriter::open(const StartInfo &start)
{
    std::error_code error;
    std::filesystem::create_directories(m_folder, error);
    if (error)
    {
        m_logger.error() << "the folder " << m_folder.string()
                         << " cannot be made: " << error.message();
        return WriteResult::FAILED;
    }
    m_path = m_folder / fileNameOf(start);
    m_file.open(m_path, std::ios::out | std::ios::trunc);
    if (!m_file.is_open())
    {
        m_logger.error() << "the file " << m_path.string() << " cannot be opened";
        return WriteResult::FAILED;
    }

    m_groups = start.groups;
    m_columns = FIXED_COLUMNS;
    m_firstColumn.clear();
    std::vector<std::string> header{"time", "config", "lost"};
    for (const GroupInfo &group : m_groups)
    {
        m_firstColumn.push_back(m_columns);
        for (const ChannelInfo &channel : group.channels)
        {
            header.push_back(group.path + "." + channel.name +
                             (channel.unit.empty() ? "" : " [" + channel.unit + "]"));
            ++m_columns;
        }
    }
    return writeLine(header);
}

void CsvTelemetryWriter::onConfig(std::uint32_t /*config*/,
                                  std::span<const std::uint16_t> /*appliedHz*/)
{
    // The columns do not depend on the rates: the file does not tell them
}

CsvTelemetryWriter::WriteResult CsvTelemetryWriter::write(const GroundRow &row)
{
    if (!m_file.is_open())
    {
        return WriteResult::FAILED;
    }
    std::vector<std::string> values(m_columns);
    values.at(0) = secondsOf(row.timeUs);
    values.at(1) = std::to_string(row.config);
    values.at(2) = row.lost == 0 ? "" : std::to_string(row.lost);
    for (const auto &[index, counts] : row.samples)
    {
        if (index >= m_groups.size())
        {
            continue;
        }
        const GroupInfo &group = m_groups.at(index);
        for (std::size_t channel = 0; channel < group.channels.size() && channel < counts.size();
             ++channel)
        {
            const ChannelInfo &info = group.channels.at(channel);
            values.at(m_firstColumn.at(index) + channel) =
                cellOf(fromCount(counts.at(channel), info.scale, info.offset),
                       decimalsOf(info.scale));
        }
    }
    return writeLine(values);
}

void CsvTelemetryWriter::close()
{
    if (m_file.is_open())
    {
        m_file.close();
    }
}

const std::filesystem::path &CsvTelemetryWriter::path() const
{
    return m_path;
}

CsvTelemetryWriter::WriteResult CsvTelemetryWriter::writeLine(
    const std::vector<std::string> &values)
{
    std::string line;
    for (std::size_t i = 0; i < values.size(); ++i)
    {
        if (i > 0)
        {
            line += ',';
        }
        line += csvField(values.at(i));
    }
    line += '\n';
    m_file << line;
    m_file.flush();
    return m_file.good() ? WriteResult::OK : WriteResult::FAILED;
}

} // namespace quadrille::telemetry
