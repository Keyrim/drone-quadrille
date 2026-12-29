#pragma once

#include "telemetry.pb.h"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

/** @brief Where the manager of telemetry sends the samples and the descriptions to the ground */
class AbsTelemetryUplink
{
  public:
    /** @brief What sendDescription() did */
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
     * @brief Open a block of samples, which the caller writes in its place
     * @note Called by a component that publishes, in its thread, with the lock of telemetry held,
     * as sealBlock(): never waits, and takes no lock.
     * @return The place of the block, of SAMPLE_BLOCK_SIZE bytes; empty when the uplink holds as
     *         many as it can. The block open is given again until it is sealed.
     */
    [[nodiscard]] virtual std::span<std::uint8_t> openBlock() = 0;

    /**
     * @brief Send the block open
     * @param size The bytes written; 0 gives the place back, and sends nothing
     */
    virtual void sealBlock(std::size_t size) = 0;

    /**
     * @brief Tell whether the blocks sent wait, the ground slow or not heard: a block is then
     * better sent full than soon
     * @return true when the uplink has little room left; from any thread, with no lock
     */
    [[nodiscard]] virtual bool isBehind() const = 0;

    /**
     * @brief Send a part of the description of a group
     * @param record The record; copied when taken
     * @return OK when taken, else why not
     */
    [[nodiscard]] virtual SendResult sendDescription(const telemetry_Description &record) = 0;
};

} // namespace quadrille::telemetry
