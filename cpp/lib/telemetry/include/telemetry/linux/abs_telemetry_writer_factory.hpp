#pragma once

#include "telemetry/linux/abs_telemetry_writer.hpp"

#include <memory>

namespace quadrille::telemetry
{

/** @brief Makes the writer of each start of each drone */
class AbsTelemetryWriterFactory
{
  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsTelemetryWriterFactory() = default;

  public:
    /**
     * @brief Make a writer, not opened
     * @return The writer
     */
    [[nodiscard]] virtual std::unique_ptr<AbsTelemetryWriter> make() = 0;
};

} // namespace quadrille::telemetry
