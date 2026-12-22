#pragma once

#include "attitude_estimation/models/quaternion.hpp"
#include "attitude_estimation/services/attitude_filter.hpp"
#include "imu/models/vector3.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <optional>
#include <random>

namespace quadrille::attitude_estimation
{

/**
 * @brief A drone whose true orientation is known: it turns as the test says, and gives the filter
 *        what its sensors would measure, with their noise, at 1 kHz
 * @note The truth is kept in doubles, by a calculation of its own: a sign wrong in the code tested
 *       is not wrong here too.
 */
class MadeUpFlight
{
  public:
    /** @brief The true angular rate, in rad/s, in the axes of the drone, at a time of a run, in
     *         seconds */
    using Rate = std::function<imu::Vector3(float)>;

    /**
     * @brief Constructor
     * @param filter The filter tested; must outlive the flight
     */
    explicit MadeUpFlight(AttitudeFilter &filter)
        : m_filter(filter)
    {
    }

    /** @brief Nothing turns */
    static imu::Vector3 still(float /*time*/)
    {
        return {};
    }

    /** @brief Slow turns in every direction */
    static imu::Vector3 everyDirection(float time)
    {
        return {.x = std::sin(0.31F * time),
                .y = 0.9F * std::cos(0.23F * time),
                .z = 0.8F * std::sin((0.17F * time) + 1.0F)};
    }

    /**
     * @brief Turn the drone at once, with nothing measured: where a test begins
     * @param rotation The axis, in the axes of the drone, times the angle in radians
     */
    void place(const imu::Vector3 &rotation)
    {
        turn(real(rotation));
    }

    /**
     * @brief Start the filter on what a still drone measures
     * @param off What the filter believes wrong: its measures are turned by it; an axis times an
     *        angle in radians
     */
    void start(const imu::Vector3 &off = {})
    {
        const Real wrong = quaternionOf(real(off));
        // The mean of 100 samples has a tenth of their noise.
        const imu::Vector3 up = single(rotated(wrong, seen({.x = 0.0, .y = 0.0, .z = G})));
        std::optional<imu::Vector3> field;
        if (!isCompassSilent)
        {
            field = single(rotated(wrong, real(measuredField())));
        }
        m_filter.start(noisy(up, ACCELERATION_NOISE / 10.0), field);
    }

    /**
     * @brief Fly, a sample every millisecond, a field every 14
     * @param seconds For how long
     * @param rateOf How the drone turns
     */
    void run(float seconds, const Rate &rateOf)
    {
        const auto samples = static_cast<int>(std::lround(seconds * 1000.0F));
        for (int k = 0; k < samples; ++k)
        {
            const float time = static_cast<float>(k) * SPAN;
            for (int part = 0; part < PARTS; ++part)
            {
                const float middle = time + ((static_cast<float>(part) + 0.5F) * SPAN / PARTS);
                const Vector rate = real(rateOf(middle));
                const double span = static_cast<double>(SPAN) / PARTS;
                turn({.x = rate.x * span, .y = rate.y * span, .z = rate.z * span});
            }
            const imu::Vector3 rate = rateOf(time + SPAN);
            m_filter.step(noisy({.x = rate.x + gyroscopeOffset.x,
                                 .y = rate.y + gyroscopeOffset.y,
                                 .z = rate.z + gyroscopeOffset.z},
                                RATE_NOISE),
                          noisy(acceleration(), ACCELERATION_NOISE),
                          SPAN);
            ++m_samples;
            if (m_samples % FIELD_EVERY == 0 && !isCompassSilent)
            {
                lastField = m_filter.takeField(measuredField());
            }
            worstGap = std::max(worstGap, gap());
            worstTilt = std::max(worstTilt, tilt());
        }
    }

    /** @return The angle between the orientation of the filter and the true one, in degrees */
    [[nodiscard]] double gap() const
    {
        const Quaternion found = m_filter.orientation();
        const Real between = times({.w = m_truth.w, .v = opposite(m_truth.v)},
                                   {.w = found.w, .v = {.x = found.x, .y = found.y, .z = found.z}});
        return 2.0 * std::atan2(length(between.v), std::fabs(between.w)) * DEGREES;
    }

    /** @return The angle between up as the filter has it and the true one, in degrees */
    [[nodiscard]] double tilt() const
    {
        const Quaternion found = m_filter.orientation();
        const Vector vertical{.x = 0.0, .y = 0.0, .z = 1.0};
        const Vector a = seen(vertical);
        const Vector b =
            rotated({.w = found.w, .v = {.x = -found.x, .y = -found.y, .z = -found.z}}, vertical);
        return std::atan2(length(crossed(a, b)), (a.x * b.x) + (a.y * b.y) + (a.z * b.z)) * DEGREES;
    }

    /** @brief Forget the worst gaps: they are kept from now on */
    void forgetWorst()
    {
        worstGap = 0.0;
        worstTilt = 0.0;
    }

    imu::Vector3 gyroscopeOffset; ///< What the calibration left on the gyroscope, in rad/s
    imu::Vector3 push;            ///< The acceleration of the drone, in the room, in m/s^2
    bool isThrustAlone{false};    ///< The altitude held: only the thrust is seen, along Z
    float fieldTurn{0.0F};        ///< What turns the field around the vertical, in radians
    bool isCompassSilent{false};  ///< No field at all
    float noise{1.0F};            ///< What the noises are multiplied by
    double worstGap{0.0};         ///< The worst gap() since forgetWorst(), in degrees
    double worstTilt{0.0};        ///< The worst tilt() since forgetWorst(), in degrees
    AttitudeFilter::FieldResult lastField{}; ///< What became of the last field

  private:
    struct Vector
    {
        double x{0.0};
        double y{0.0};
        double z{0.0};
    };

    struct Real
    {
        double w{1.0};
        Vector v;
    };

    static constexpr double G = 9.81;
    static constexpr double DEGREES = 180.0 / std::numbers::pi;
    static constexpr float SPAN = 0.001F;              ///< Between two samples, in seconds
    static constexpr int PARTS = 10;                   ///< The steps of the truth in a sample
    static constexpr int FIELD_EVERY = 14;             ///< Samples
    static constexpr double RATE_NOISE = 0.003;        ///< rad/s
    static constexpr double ACCELERATION_NOISE = 0.05; ///< m/s^2
    static constexpr double FIELD_NOISE = 0.4;         ///< uT
    static constexpr unsigned SEED = 1;

    static Vector real(const imu::Vector3 &vector)
    {
        return {.x = vector.x, .y = vector.y, .z = vector.z};
    }

    static imu::Vector3 single(const Vector &vector)
    {
        return {.x = static_cast<float>(vector.x),
                .y = static_cast<float>(vector.y),
                .z = static_cast<float>(vector.z)};
    }

    static Vector opposite(const Vector &vector)
    {
        return {.x = -vector.x, .y = -vector.y, .z = -vector.z};
    }

    static double length(const Vector &vector)
    {
        return std::hypot(vector.x, vector.y, vector.z);
    }

    static Vector crossed(const Vector &a, const Vector &b)
    {
        return {.x = (a.y * b.z) - (a.z * b.y),
                .y = (a.z * b.x) - (a.x * b.z),
                .z = (a.x * b.y) - (a.y * b.x)};
    }

    static Real times(const Real &a, const Real &b)
    {
        const Vector square = crossed(a.v, b.v);
        return {.w = (a.w * b.w) - (a.v.x * b.v.x) - (a.v.y * b.v.y) - (a.v.z * b.v.z),
                .v = {.x = (a.w * b.v.x) + (b.w * a.v.x) + square.x,
                      .y = (a.w * b.v.y) + (b.w * a.v.y) + square.y,
                      .z = (a.w * b.v.z) + (b.w * a.v.z) + square.z}};
    }

    static Vector rotated(const Real &turn, const Vector &vector)
    {
        return times(times(turn, {.w = 0.0, .v = vector}), {.w = turn.w, .v = opposite(turn.v)}).v;
    }

    static Real quaternionOf(const Vector &rotation)
    {
        const double angle = length(rotation);
        if (angle == 0.0)
        {
            return {};
        }
        const double share = std::sin(angle / 2.0) / angle;
        return {.w = std::cos(angle / 2.0),
                .v = {.x = share * rotation.x, .y = share * rotation.y, .z = share * rotation.z}};
    }

    void turn(const Vector &rotation)
    {
        m_truth = times(m_truth, quaternionOf(rotation));
    }

    /** @brief A vector of the room, in the axes of the drone */
    [[nodiscard]] Vector seen(const Vector &room) const
    {
        return rotated({.w = m_truth.w, .v = opposite(m_truth.v)}, room);
    }

    [[nodiscard]] imu::Vector3 acceleration() const
    {
        if (isThrustAlone)
        {
            return single({.x = 0.0, .y = 0.0, .z = G / seen({.x = 0.0, .y = 0.0, .z = 1.0}).z});
        }
        return single(seen({.x = push.x, .y = push.y, .z = G + push.z}));
    }

    /** @brief The field of the room, 48 uT, 64 degrees down, as in France, with its noise */
    [[nodiscard]] imu::Vector3 measuredField()
    {
        const Vector room = rotated(quaternionOf({.x = 0.0, .y = 0.0, .z = fieldTurn}),
                                    {.x = 0.0, .y = 21.0, .z = -43.0});
        return noisy(single(seen(room)), FIELD_NOISE);
    }

    [[nodiscard]] imu::Vector3 noisy(const imu::Vector3 &value, double deviation)
    {
        std::normal_distribution<double> draw(0.0, deviation);
        const auto next = [&] { return noise * static_cast<float>(draw(m_random)); };
        const float x = next();
        const float y = next();
        const float z = next();
        return {.x = value.x + x, .y = value.y + y, .z = value.z + z};
    }

    AttitudeFilter &m_filter;
    Real m_truth;
    int m_samples{0};
    // NOLINTNEXTLINE(cert-msc32-c,cert-msc51-cpp): a fixed seed, so that a run is reproducible
    std::mt19937 m_random{SEED};
};

} // namespace quadrille::attitude_estimation
