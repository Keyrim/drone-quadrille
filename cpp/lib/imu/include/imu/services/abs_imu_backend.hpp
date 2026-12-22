#pragma once

#include "imu/models/imu_measures.hpp"
#include "imu/models/vector3.hpp"
#include "imu/types/step_result.hpp"

#include <cstdint>
#include <optional>

namespace quadrille::imu
{

class AbsImuBackendListener;

/**
 * @brief The chips of an IMU on their bus: the steps that start them and read them, and their
 *        data ready; what is proper to the chips is behind it
 * @note One step runs at a time: the next one starts once the previous one has ended, or is
 *       aborted. The steps, abort() and what tells of a read are called from one task.
 */
class AbsImuBackend
{
  public:
    /** @brief Why start() failed */
    enum class StartResult : std::uint8_t
    {
        OK,            ///< The data ready is told from now on
        NO_DATA_READY, ///< The data ready could not be set up
    };

  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsImuBackend() = default;

  public:
    /**
     * @brief Start telling the data ready; called once, before the first step
     * @param listener Told, from an interrupt, each data ready from now on, whatever runs, and
     *        the end of each step; must outlive the backend
     * @return OK if the data ready is told, else why not
     */
    [[nodiscard]] virtual StartResult start(AbsImuBackendListener &listener) = 0;

    /**
     * @brief Start the probe: the bus freed if it is held, then the chip checked, there and the
     *        one expected
     * @return OK when the step started, its end told by onStepDone(); else the step failed at
     *         once, and onStepDone() is not called
     */
    [[nodiscard]] virtual StepResult probe() = 0;

    /**
     * @brief Start the configuration: the registers of the chips written
     * @note A compass that fails does not fail the step: compassResult() tells it.
     * @return OK when the step started, its end told by onStepDone(); else the step failed at
     *         once, and onStepDone() is not called
     */
    [[nodiscard]] virtual StepResult configure() = 0;

    /**
     * @brief Start the read of a sample
     * @note A compass that fails does not fail the step: compassResult() tells it.
     * @return OK when the step started, its end told by onStepDone(); else the step failed at
     *         once, and onStepDone() is not called
     */
    [[nodiscard]] virtual StepResult read() = 0;

    /**
     * @brief Abort the step that runs; nothing when none runs
     * @note Once it returns, onStepDone() is not called for the step aborted.
     */
    virtual void abort() = 0;

    /**
     * @brief Get the values of the last read that ended OK
     * @return The measures, not corrected, in the axes of the sensors; each empty when the chips
     *         did not give it
     */
    [[nodiscard]] virtual ImuMeasures measures() const = 0;

    /**
     * @brief Get whether the read that just ended OK was a turn of the compass: the compass was
     *        read in it, or would have been had its last configure not failed
     * @note It tells nothing after a read that failed or was aborted.
     * @return true at a turn, whether the compass answered or not
     */
    [[nodiscard]] virtual bool isCompassTurn() const = 0;

    /**
     * @brief Get the field of the last turn of the compass
     * @return The magnetic field, in microtesla, not corrected, in the axes of the sensors, those
     *         of the measures; empty when the compass failed, when an axis overflowed, or before
     * its first turn since the last configure
     */
    [[nodiscard]] virtual std::optional<Vector3> magneticField() const = 0;

    /**
     * @brief Get how the last try of the compass ended, in a configure or a read
     * @return OK, or why the compass failed
     */
    [[nodiscard]] virtual StepResult compassResult() const = 0;
};

} // namespace quadrille::imu
