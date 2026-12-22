#pragma once

#include "telemetry.pb.h"

#include <cstdint>

namespace quadrille::telemetry
{

/** @brief Where the manager of telemetry sends its records to the ground */
class AbsTelemetryUplink
{
  public:
    /** @brief What a send did */
    enum class SendResult : std::uint8_t
    {
        OK,    ///< The record is taken
        FULL,  ///< The record is not taken: the delivery has no place for it now
        FAILED ///< The record is not taken, and will not be
    };

  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsTelemetryUplink() = default;

  public:
    /**
     * @brief Send a record of samples
     * @param record The record; copied when taken
     * @return OK when taken, else why not
     */
    [[nodiscard]] virtual SendResult sendSamples(const telemetry_Samples &record) = 0;

    /**
     * @brief Send a part of the description of a group
     * @param record The record; copied when taken
     * @return OK when taken, else why not
     */
    [[nodiscard]] virtual SendResult sendDescription(const telemetry_Description &record) = 0;
};

} // namespace quadrille::telemetry
