#pragma once

#include "imu/models/imu_config.hpp"
#include "imu/models/sensor_calibration.hpp"
#include "imu/models/vector3.hpp"

#include <array>

namespace quadrille::imu
{

/**
 * @brief Turns a raw measure, in the axes of the sensors, into a measure of the drone: calibrated,
 *        in its axes, X forward, Y left, Z up
 */
class ImuCorrection
{
  public:
    /**
     * @brief Constructor
     * @param config What to correct and how to turn; valid, as isValid() says
     */
    explicit ImuCorrection(const ImuConfig &config);

    /**
     * @brief Correct an angular rate
     * @param raw As the gyroscope gives it, in rad/s
     * @return The angular rate of the drone, in rad/s
     */
    [[nodiscard]] Vector3 angularRate(const Vector3 &raw) const;

    /**
     * @brief Correct an acceleration
     * @param raw As the accelerometer gives it, in m/s^2
     * @return The acceleration of the drone, in m/s^2
     */
    [[nodiscard]] Vector3 acceleration(const Vector3 &raw) const;

    /**
     * @brief Correct a magnetic field
     * @param raw As the compass gives it, in microtesla
     * @return The field in the axes of the drone, in microtesla
     */
    [[nodiscard]] Vector3 magneticField(const Vector3 &raw) const;

  private:
    /**
     * @brief Calibrate a measure, then turn it
     * @param calibration The calibration of its sensor
     * @param raw The measure
     * @return The measure of the drone
     */
    [[nodiscard]] Vector3 correct(const SensorCalibration &calibration, const Vector3 &raw) const;

    SensorCalibration m_gyroscope;
    SensorCalibration m_accelerometer;
    SensorCalibration m_compass;
    /** @brief The axes of the drone, forward, left then up, in those of the sensors */
    std::array<Vector3, 3> m_axes;
};

} // namespace quadrille::imu
