#pragma once

#include "attitude/models/quaternion.hpp"
#include "attitude/services/abs_attitude_filter.hpp"
#include "imu/models/vector3.hpp"
#include "motor/models/motor_thrusts.hpp"
#include "true_turns.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <numbers>
#include <optional>
#include <random>

namespace quadrille::attitude
{

/** @brief The thrusts of a drone in the air, of a hover */
inline constexpr motor::MotorThrusts HOVER_THRUSTS{
    .frontRight = 0.143F, .rearLeft = 0.143F, .frontLeft = 0.143F, .rearRight = 0.143F};

/** @brief How a drone turns: its true angular rate, in rad/s, in its axes, at a time in seconds */
namespace turns
{

    /** @brief Nothing turns */
    inline imu::Vector3 still(float /*time*/)
    {
        return {};
    }

    /** @brief Slow turns in every direction */
    inline imu::Vector3 everyDirection(float time)
    {
        // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): three
        // sines of no common period
        return {.x = std::sin(0.31F * time),
                .y = 0.9F * std::cos(0.23F * time),
                .z = 0.8F * std::sin((0.17F * time) + 1.0F)};
        // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)
    }

} // namespace turns

/**
 * @brief A drone whose true orientation is known: it turns as the test says, and gives the filter
 *        what its sensors would measure, with their noise, at 1 kHz
 */
class MadeUpFlight
{
  public:
    /** @brief The true angular rate at a time of a run, as those of turns */
    using Rate = std::function<imu::Vector3(float)>;

    /** @brief What holds the drone */
    enum class Where : std::uint8_t
    {
        GROUND, ///< Nothing moves it but push; the thrusts given are those of the test
        AIR,    ///< Its thrusts, which hold its height at any lean, against the drag of its rotors
        FALL    ///< Nothing: its motors are cut, and push less and less as they slow down
    };

    /**
     * @brief Constructor
     * @param filter The filter tested; must outlive the flight
     */
    explicit MadeUpFlight(AbsAttitudeFilter &filter)
        : m_filter(filter)
    {
    }

    /**
     * @brief Turn the drone at once, with nothing measured: where a test begins
     * @param rotation The axis, in the axes of the drone, times the angle in radians
     */
    void place(const imu::Vector3 &rotation)
    {
        m_truth = truth::times(m_truth, truth::around(truth::from(rotation)));
    }

    /**
     * @brief Start the filter on what a still drone measures
     * @param off What the filter believes wrong: its measures are turned by it; an axis times an
     *        angle in radians
     */
    void start(const imu::Vector3 &off = {})
    {
        const truth::Turn wrong = truth::around(truth::from(off));
        std::optional<imu::Vector3> field;
        if (!isCompassSilent)
        {
            field = truth::toFloats(truth::turned(wrong, truth::from(measuredField())));
        }
        m_filter.start(noisy(truth::toFloats(truth::turned(wrong, seen(GRAVITY_IN_ROOM))),
                             ACCELERATION_NOISE * MEAN_OF_100),
                       field);
    }

    /**
     * @brief Fly, a sample every millisecond, a field every 14
     * @param seconds For how long
     * @param rateOf How the drone turns
     */
    void run(float seconds, const Rate &rateOf)
    {
        const auto samples = static_cast<int>(std::lround(seconds / SPAN));
        for (int k = 0; k < samples; ++k)
        {
            const float time = static_cast<float>(k) * SPAN;
            turnTruth(time, rateOf);
            measure(rateOf(time + SPAN), acceleration(), SPAN);
            worstGap = std::max(worstGap, gap());
            worstTilt = std::max(worstTilt, tilt());
        }
    }

    /**
     * @brief Fly with nothing measured, then give the filter one sample for all of it
     * @param seconds For how long
     * @param rateOf How the drone turns
     */
    void silence(float seconds, const Rate &rateOf)
    {
        const auto samples = static_cast<int>(std::lround(seconds / SPAN));
        imu::Vector3 last;
        for (int k = 0; k < samples; ++k)
        {
            turnTruth(static_cast<float>(k) * SPAN, rateOf);
            last = acceleration();
        }
        measure(rateOf(seconds), last, seconds);
    }

    /** @return The true speed of the drone, in m/s, in its axes */
    [[nodiscard]] imu::Vector3 speed() const
    {
        return truth::toFloats(seen(m_speed));
    }

    /** @return The angle between the orientation of the filter and the true one, in degrees */
    [[nodiscard]] double gap() const
    {
        return truth::angleOf(truth::times(truth::undone(m_truth), found())) * DEGREES;
    }

    /** @return The angle between up as the filter has it and the true one, in degrees */
    [[nodiscard]] double tilt() const
    {
        return truth::angleBetween(seen(GRAVITY_IN_ROOM),
                                   truth::turned(truth::undone(found()), GRAVITY_IN_ROOM)) *
               DEGREES;
    }

    /** @brief Forget the worst gaps: they are kept from now on */
    void forgetWorst()
    {
        worstGap = 0.0;
        worstTilt = 0.0;
    }

    Where where{Where::GROUND};   ///< What holds the drone
    imu::Vector3 gyroscopeOffset; ///< What the calibration left on the gyroscope, in rad/s
    motor::MotorThrusts thrusts;  ///< Those the filter is given; four 0: on the ground, cut
    std::optional<double> share;  ///< What each motor gives in the air, of its most, whatever the
                                  ///< lean; none: what holds the height
    imu::Vector3 push;            ///< The acceleration of the drone, in the room, in m/s^2
    bool isThrustAlone{false};    ///< The altitude held: only the thrust is seen, along Z
    float fieldTurn{0.0F};        ///< What turns the field around the vertical, in radians
    bool isCompassSilent{false};  ///< No field at all
    float noise{1.0F};            ///< What the noises are multiplied by
    double worstGap{0.0};         ///< The worst gap() since forgetWorst(), in degrees
    double worstTilt{0.0};        ///< The worst tilt() since forgetWorst(), in degrees

  private:
    static constexpr double DEGREES = 180.0 / std::numbers::pi;
    static constexpr float SPAN = 0.001F;              ///< Between two samples, in seconds
    static constexpr int PARTS = 10;                   ///< The steps of the truth in a sample
    static constexpr int FIELD_EVERY = 14;             ///< Samples
    static constexpr double RATE_NOISE = 0.003;        ///< rad/s
    static constexpr double ACCELERATION_NOISE = 0.05; ///< m/s^2
    static constexpr double FIELD_NOISE = 0.4;         ///< uT
    static constexpr double MEAN_OF_100 = 0.1;         ///< The noise left on a mean of 100
    static constexpr unsigned SEED = 1;

    static constexpr truth::Vector GRAVITY_IN_ROOM{.x = 0.0, .y = 0.0, .z = 9.81}; ///< m/s^2
    static constexpr double DRAG_OF_ROTORS = 0.3226; ///< In 1/s, for rotors at their highest speed
    static constexpr double MASS = 0.70;             ///< kg
    static constexpr double MOST_THRUST = 48.0;      ///< Of the four motors, in N
    static constexpr double LEAST_SHARE = 0.01;      ///< Of a motor that turns
    static constexpr double SHARE_LEFT = 0.92;       ///< Of a thrust, a sample after the cut
    static constexpr double LEAST_LIFT = 0.3;        ///< Leaning more, the drone falls
    static constexpr int MOTORS = 4;

    /** @brief The field of the Earth, 48 uT, 64 degrees down, as in France */
    static constexpr truth::Vector FIELD_IN_ROOM{.x = 0.0, .y = 21.0, .z = -43.0};

    /** @brief The orientation of the filter */
    [[nodiscard]] truth::Turn found() const
    {
        const Quaternion found = m_filter.orientation();
        return {.w = found.w, .v = {.x = found.x, .y = found.y, .z = found.z}};
    }

    /** @brief A vector of the room, in the axes of the drone */
    [[nodiscard]] truth::Vector seen(const truth::Vector &room) const
    {
        return truth::turned(truth::undone(m_truth), room);
    }

    /** @brief Turn the drone for a sample, in small steps */
    void turnTruth(float time, const Rate &rateOf)
    {
        constexpr float PART = SPAN / PARTS;
        for (int part = 0; part < PARTS; ++part)
        {
            const imu::Vector3 rate = rateOf(time + ((static_cast<float>(part) + 0.5F) * PART));
            place({.x = rate.x * PART, .y = rate.y * PART, .z = rate.z * PART});
        }
    }

    /** @brief Give the filter a sample, and a field at its turn */
    void measure(const imu::Vector3 &rate, const imu::Vector3 &acceleration, float span)
    {
        // One after the other: the noises are drawn in this order.
        const imu::Vector3 angularRate = noisy({.x = rate.x + gyroscopeOffset.x,
                                                .y = rate.y + gyroscopeOffset.y,
                                                .z = rate.z + gyroscopeOffset.z},
                                               RATE_NOISE);
        const imu::Vector3 measured = noisy(acceleration, ACCELERATION_NOISE);
        m_filter.step({.angularRate = angularRate,
                       .acceleration = measured,
                       .span = span,
                       .thrusts = thrusts,
                       .hasTakenOff = m_hasTakenOff});
        m_hasTakenOff = where == Where::AIR;
        if (where != Where::GROUND)
        {
            // Those of the sample after: the filter is given the ones of the turn before.
            const float each = where == Where::AIR ? static_cast<float>(m_share) : 0.0F;
            thrusts = {.frontRight = each, .rearLeft = each, .frontLeft = each, .rearRight = each};
        }
        ++m_samples;
        if (m_samples % FIELD_EVERY == 0 && !isCompassSilent)
        {
            // Refused or not, the tests read what it does to the orientation.
            static_cast<void>(m_filter.takeField(measuredField()));
        }
    }

    /** @brief Move the drone for a sample, and get what its accelerometer sees */
    [[nodiscard]] imu::Vector3 acceleration()
    {
        switch (where)
        {
            case Where::AIR:
                return truth::toFloats(flown());
            case Where::FALL:
                m_share *= SHARE_LEFT;
                return truth::toFloats(pushed());
            case Where::GROUND:
                m_speed = {};
                break;
        }
        if (isThrustAlone)
        {
            const double upright = seen(GRAVITY_IN_ROOM).z / GRAVITY_IN_ROOM.z;
            return truth::toFloats({.x = 0.0, .y = 0.0, .z = GRAVITY_IN_ROOM.z / upright});
        }
        return truth::toFloats(seen({.x = push.x, .y = push.y, .z = GRAVITY_IN_ROOM.z + push.z}));
    }

    /** @brief Move the drone by its thrusts and its drag, which are what it sees, in m/s^2 */
    [[nodiscard]] truth::Vector flown()
    {
        const truth::Vector dragged = draggedBack();
        const double lift = std::max(seen({.x = 0.0, .y = 0.0, .z = 1.0}).z, LEAST_LIFT);
        const double wanted = (GRAVITY_IN_ROOM.z - truth::turned(m_truth, dragged).z) / lift;
        m_share = share.value_or(std::clamp(wanted * MASS / MOST_THRUST, LEAST_SHARE, 1.0));
        return pushed();
    }

    /** @brief What the drag of the rotors, at their speed, makes of its speed, in m/s^2 */
    [[nodiscard]] truth::Vector draggedBack() const
    {
        const truth::Vector across = seen(m_speed);
        const double drag = DRAG_OF_ROTORS * MOTORS * std::sqrt(m_share);
        return {.x = -drag * across.x, .y = -drag * across.y, .z = 0.0};
    }

    /** @brief Move the drone by the thrust and the drag of its rotors, which are what it sees */
    [[nodiscard]] truth::Vector pushed()
    {
        const truth::Vector dragged = draggedBack();
        const truth::Vector felt{.x = dragged.x, .y = dragged.y, .z = m_share * MOST_THRUST / MASS};
        const truth::Vector push = truth::turned(m_truth, felt);
        m_speed = {.x = m_speed.x + (SPAN * push.x),
                   .y = m_speed.y + (SPAN * push.y),
                   .z = m_speed.z + (SPAN * (push.z - GRAVITY_IN_ROOM.z))};
        return felt;
    }

    [[nodiscard]] imu::Vector3 measuredField()
    {
        const truth::Turn disturbed = truth::around({.x = 0.0, .y = 0.0, .z = fieldTurn});
        return noisy(truth::toFloats(seen(truth::turned(disturbed, FIELD_IN_ROOM))), FIELD_NOISE);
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

    AbsAttitudeFilter &m_filter;
    truth::Turn m_truth;
    truth::Vector m_speed; ///< In the room, in m/s
    /** @brief What each motor gives in the air, as a share of its most: at first, that of a hover
     */
    double m_share{GRAVITY_IN_ROOM.z * MASS / MOST_THRUST};
    int m_samples{0};
    bool m_hasTakenOff{false};
    // NOLINTNEXTLINE(cert-msc32-c,cert-msc51-cpp): a fixed seed, so that a run is reproducible
    std::mt19937 m_random{SEED};
};

} // namespace quadrille::attitude
