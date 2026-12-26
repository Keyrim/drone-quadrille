#include "recorded_flight.hpp"

#include "attitude/constants/filter_settings.hpp"
#include "attitude/models/angles.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/utilities/rotations.hpp"
#include "imu/models/vector3.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <act_os/clock.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <format>
#include <istream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace quadrille::attitude
{

namespace
{

    // The place of each measure in COLUMNS: that of its first column.
    constexpr std::size_t TIME = 0;
    constexpr std::size_t RATE = TIME + 1;
    constexpr std::size_t ACCELERATION = RATE + 3;
    constexpr std::size_t FIELD = ACCELERATION + 3;
    constexpr std::size_t THRUSTS = FIELD + 3;
    constexpr std::size_t THROTTLE = THRUSTS + 4;
    constexpr std::size_t EXACT = THROTTLE + 1;
    constexpr std::size_t HEIGHT = EXACT + 3;
    constexpr std::size_t COUNT = HEIGHT + 1;

    /** @brief The columns of a replay, without their unit */
    constexpr std::array<std::string_view, COUNT> COLUMNS{"time",
                                                          "imu.gyro.x",
                                                          "imu.gyro.y",
                                                          "imu.gyro.z",
                                                          "imu.accel.x",
                                                          "imu.accel.y",
                                                          "imu.accel.z",
                                                          "imu.mag.x",
                                                          "imu.mag.y",
                                                          "imu.mag.z",
                                                          "attitude.thrusts.front_right",
                                                          "attitude.thrusts.rear_left",
                                                          "attitude.thrusts.front_left",
                                                          "attitude.thrusts.rear_right",
                                                          "attitude.setpoint.throttle",
                                                          "sim.angles.roll",
                                                          "sim.angles.pitch",
                                                          "sim.angles.heading",
                                                          "sim.position.z"};

    /** @brief The values of a line, in the order of COLUMNS; none for an empty cell */
    using Values = std::array<std::optional<double>, COUNT>;

    /** @brief The cells of a line */
    std::vector<std::string_view> cellsOf(std::string_view line)
    {
        std::vector<std::string_view> cells;
        std::size_t start = 0;
        for (std::size_t comma = line.find(','); comma != std::string_view::npos;
             comma = line.find(',', start))
        {
            cells.push_back(line.substr(start, comma - start));
            start = comma + 1;
        }
        cells.push_back(line.substr(start));
        return cells;
    }

    /** @brief The number that a whole cell is, if it is a finite one */
    std::optional<double> numberOf(std::string_view cell)
    {
        double value = 0.0;
        const char *const end = std::to_address(cell.end());
        const auto [stop, error] = std::from_chars(std::to_address(cell.begin()), end, value);
        if (error != std::errc{} || stop != end || !std::isfinite(value))
        {
            return std::nullopt;
        }
        return value;
    }

    /** @brief The three values from a column on, if none is empty */
    std::optional<imu::Vector3> vectorOf(const Values &values, std::size_t first)
    {
        const std::optional<double> &x = values.at(first);
        const std::optional<double> &y = values.at(first + 1);
        const std::optional<double> &z = values.at(first + 2);
        if (!x.has_value() || !y.has_value() || !z.has_value())
        {
            return std::nullopt;
        }
        return imu::Vector3{.x = static_cast<float>(*x),
                            .y = static_cast<float>(*y),
                            .z = static_cast<float>(*z)};
    }

    RecordedRow rowOf(double seconds, const Values &values)
    {
        RecordedRow row{.time =
                            act::os::Clock::time_point{std::chrono::round<act::os::Clock::duration>(
                                std::chrono::duration<double>{seconds})},
                        .angularRate = vectorOf(values, RATE),
                        .acceleration = vectorOf(values, ACCELERATION),
                        .field = vectorOf(values, FIELD),
                        .thrusts = {},
                        .throttle = {},
                        .exact = {},
                        .height = {}};
        const std::optional<imu::Vector3> three = vectorOf(values, THRUSTS);
        const std::optional<double> &fourth = values.at(THRUSTS + 3);
        if (three.has_value() && fourth.has_value())
        {
            row.thrusts = motor::MotorThrusts{.frontRight = three->x,
                                              .rearLeft = three->y,
                                              .frontLeft = three->z,
                                              .rearRight = static_cast<float>(*fourth)};
        }
        if (const std::optional<imu::Vector3> angles = vectorOf(values, EXACT); angles.has_value())
        {
            row.exact =
                orientationOf({.roll = angles->x, .pitch = angles->y, .heading = angles->z});
        }
        if (const std::optional<double> &throttle = values.at(THROTTLE); throttle.has_value())
        {
            row.throttle = static_cast<float>(*throttle);
        }
        if (const std::optional<double> &height = values.at(HEIGHT); height.has_value())
        {
            row.height = static_cast<float>(*height);
        }
        return row;
    }

} // namespace

RecordingResult readRecording(std::istream &csv, std::vector<RecordedRow> &rows, std::string &error)
{
    std::string line;
    std::getline(csv, line);
    const std::vector<std::string_view> names = cellsOf(line);
    const std::size_t width = names.size();
    std::array<std::size_t, COUNT> places{};
    for (std::size_t column = 0; column < COUNT; ++column)
    {
        const auto place = std::ranges::find_if(names, [column](std::string_view name) {
            return name.substr(0, name.find(' ')) == COLUMNS.at(column);
        });
        if (place == names.end())
        {
            error = std::format("no column {}", COLUMNS.at(column));
            return RecordingResult::NO_COLUMN;
        }
        places.at(column) = static_cast<std::size_t>(place - names.begin());
    }

    // A line that ends the file is not whole: getline() reached its end, not that of the line.
    std::string text;
    for (std::size_t number = 2; std::getline(csv, text) && !csv.eof(); ++number)
    {
        const std::vector<std::string_view> cells = cellsOf(text);
        if (cells.size() != width)
        {
            error = std::format("line {}: {} cells, not {}", number, cells.size(), width);
            return RecordingResult::WRONG_LINE;
        }
        Values values;
        for (std::size_t column = 0; column < COUNT; ++column)
        {
            const std::string_view cell = cells.at(places.at(column));
            values.at(column) = numberOf(cell);
            // Only the time is in every row.
            if (!values.at(column).has_value() && (!cell.empty() || column == TIME))
            {
                error = std::format("line {}: {} is not a number: '{}'",
                                    number,
                                    COLUMNS.at(column),
                                    cell);
                return RecordingResult::NOT_A_NUMBER;
            }
        }
        rows.push_back(rowOf(values.at(TIME).value_or(0.0), values));
    }
    if (rows.empty())
    {
        error = "no row";
        return RecordingResult::NO_ROW;
    }
    return RecordingResult::OK;
}

Quaternion orientationOf(const Angles &angles)
{
    // The nose to the north is the X axis of the drone along the Y axis of the room.
    constexpr float NORTH = 90.0F;
    const Quaternion heading = fromRotation({.z = (NORTH - angles.heading) * RADIANS});
    const Quaternion pitch = fromRotation({.y = -angles.pitch * RADIANS});
    const Quaternion roll = fromRotation({.x = angles.roll * RADIANS});
    return normalized(product(heading, product(pitch, roll)));
}

} // namespace quadrille::attitude
