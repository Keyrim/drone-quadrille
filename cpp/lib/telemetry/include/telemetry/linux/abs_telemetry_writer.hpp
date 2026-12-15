#pragma once

#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"

#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

/** @brief Where the rows of one start of one drone are written */
class AbsTelemetryWriter
{
  public:
    /** @brief What open() and write() did */
    enum class WriteResult : std::uint8_t
    {
        OK,    ///< Done
        FAILED ///< Not done
    };

  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsTelemetryWriter() = default;

  public:
    /**
     * @brief Open the output of a start, once its description is whole
     * @param start The start, with its groups
     * @return OK, or FAILED: nothing is written after
     */
    [[nodiscard]] virtual WriteResult open(const StartInfo &start) = 0;

    /**
     * @brief Tell the rates a configuration applied, once its description is whole
     * @param config The number of the configuration
     * @param appliedHz The rate applied to each group, by index of group
     */
    virtual void onConfig(std::uint32_t config, std::span<const std::uint16_t> appliedHz) = 0;

    /**
     * @brief Write a row
     * @param row The row
     * @return OK, or FAILED
     */
    [[nodiscard]] virtual WriteResult write(const GroundRow &row) = 0;

    /** @brief Close the output: nothing is written after */
    virtual void close() = 0;
};

} // namespace quadrille::telemetry
