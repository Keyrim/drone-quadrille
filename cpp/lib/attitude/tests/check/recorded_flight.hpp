#pragma once

#include "attitude/models/angles.hpp"
#include "attitude/models/quaternion.hpp"
#include "imu/models/vector3.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <act_os/clock.hpp>

#include <cstdint>
#include <istream>
#include <optional>
#include <string>
#include <vector>

namespace quadrille::attitude
{

/** @brief What a row of the telemetry of a simulated flight says of the attitude; a measure whose
 *         cells are not all filled is empty */
struct RecordedRow
{
    act::os::Clock::time_point time;            ///< Its time
    std::optional<imu::Vector3> angularRate;    ///< `imu.gyro`, in rad/s
    std::optional<imu::Vector3> acceleration;   ///< `imu.accel`, in m/s^2
    std::optional<imu::Vector3> field;          ///< `imu.mag`, in microtesla
    std::optional<motor::MotorThrusts> thrusts; ///< `attitude.thrusts`: given to motor in the turn
                                                ///< of the row, so after its sample
    std::optional<float> throttle;              ///< `attitude.setpoint.throttle`: that of this turn
    std::optional<Quaternion> exact;            ///< The orientation of `sim.angles`
    std::optional<float> height;                ///< `sim.position.z`, in m
};

/** @brief What became of the reading of a recording */
enum class RecordingResult : std::uint8_t
{
    OK,           ///< Read
    NO_COLUMN,    ///< Refused: a column is missing
    WRONG_LINE,   ///< Refused: a line has not the cells of the first one
    NOT_A_NUMBER, ///< Refused: a cell is not a number
    NO_ROW        ///< Refused: nothing after the names of the columns
};

/**
 * @brief Read the telemetry.csv of a simulated flight, as `backend` writes it
 * @note A last line without its end is left out: a `backend` that is killed leaves one.
 * @param csv The file
 * @param rows Its rows, in order; to be read when OK only
 * @param error Why it is refused, with the column or the line; unchanged when OK
 * @return OK, or why it is refused
 */
[[nodiscard]] RecordingResult readRecording(std::istream &csv,
                                            std::vector<RecordedRow> &rows,
                                            std::string &error);

/**
 * @brief Get the orientation that a pilot says so: anglesOf(), the other way
 * @param angles The angles, in degrees
 * @return The orientation, of norm 1
 */
[[nodiscard]] Quaternion orientationOf(const Angles &angles);

} // namespace quadrille::attitude
