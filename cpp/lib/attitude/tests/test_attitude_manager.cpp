#include "attitude/constants/control_settings.hpp"
#include "attitude/constants/loop_timings.hpp"
#include "attitude/models/angle_setpoint.hpp"
#include "attitude/models/angles.hpp"
#include "attitude/models/attitude_data.hpp"
#include "attitude/models/filter_sample.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "attitude/models/setpoint.hpp"
#include "attitude/services/abs_attitude_filter.hpp"
#include "attitude/services/attitude_estimator.hpp"
#include "attitude/services/attitude_manager.hpp"
#include "attitude/services/null_attitude_listener.hpp"
#include "attitude/types/attitude_event.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/types/heading_state.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "attitude/utilities/rotations.hpp"
#include "broken_attitude_filter.hpp"
#include "capture_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/services/esc_manager.hpp"
#include "fake_esc_backend.hpp"
#include "imu/models/vector3.hpp"
#include "imu/types/compass_state.hpp"
#include "imu/types/imu_state.hpp"
#include "made_up_imu.hpp"
#include "motor/models/motor_spin.hpp"
#include "motor/models/motor_thrusts.hpp"
#include "motor/services/motor_manager.hpp"
#include "recording_attitude_filter.hpp"
#include "recording_attitude_listener.hpp"
#include "recording_telemetry.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"

#include <gtest/gtest.h>

#include <act_ao/manual_active_object.hpp>
#include <act_foundation/pointer_callback.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <type_traits>
#include <vector>

namespace quadrille::attitude
{
namespace
{

    using imu::CompassState;
    using imu::ImuState;
    using imu::Vector3;
    using std::chrono::milliseconds;

    static_assert(std::is_base_of_v<AbsAttitudeListener, NullAttitudeListener> &&
                  !std::is_abstract_v<NullAttitudeListener>);

    /** @brief The value of a count of each kind of channel: an angle, a rate, and a share of the
     * most thrust */
    constexpr float ANGLE_SCALE = 0.01F;
    constexpr float RATE_SCALE = 0.0011F;
    constexpr float SHARE_SCALE = 0.0001F;
    /** @brief The same, of what is inside the loop: a number of the quaternion, the offset learnt,
     *         and the integral and the derivative */
    constexpr float QUATERNION_SCALE = 0.00005F;
    constexpr float OFFSET_SCALE = 0.00001F;
    constexpr float FINE_SHARE_SCALE = 0.00002F;

    constexpr std::array<telemetry::ChannelSpec, 3> ANGLE_CHANNELS{
        {{.name = "roll", .unit = "deg", .scale = ANGLE_SCALE},
         {.name = "pitch", .unit = "deg", .scale = ANGLE_SCALE},
         {.name = "heading", .unit = "deg", .scale = ANGLE_SCALE, .offset = 180.0F}}};
    constexpr std::array<telemetry::ChannelSpec, 3> RATE_CHANNELS{
        {{.name = "x", .unit = "rad/s", .scale = RATE_SCALE},
         {.name = "y", .unit = "rad/s", .scale = RATE_SCALE},
         {.name = "z", .unit = "rad/s", .scale = RATE_SCALE}}};
    constexpr std::array<telemetry::ChannelSpec, 4> SETPOINT_CHANNELS{
        {{.name = "x", .unit = "rad/s", .scale = RATE_SCALE},
         {.name = "y", .unit = "rad/s", .scale = RATE_SCALE},
         {.name = "z", .unit = "rad/s", .scale = RATE_SCALE},
         {.name = "throttle", .unit = "", .scale = SHARE_SCALE}}};
    constexpr std::array<telemetry::ChannelSpec, 4> THRUST_CHANNELS{
        {{.name = "front_right", .unit = "", .scale = SHARE_SCALE},
         {.name = "rear_left", .unit = "", .scale = SHARE_SCALE},
         {.name = "front_left", .unit = "", .scale = SHARE_SCALE},
         {.name = "rear_right", .unit = "", .scale = SHARE_SCALE}}};
    constexpr std::array<telemetry::ChannelSpec, 4> ORIENTATION_CHANNELS{
        {{.name = "w", .unit = "", .scale = QUATERNION_SCALE},
         {.name = "x", .unit = "", .scale = QUATERNION_SCALE},
         {.name = "y", .unit = "", .scale = QUATERNION_SCALE},
         {.name = "z", .unit = "", .scale = QUATERNION_SCALE}}};
    constexpr std::array<telemetry::ChannelSpec, 3> OFFSET_CHANNELS{
        {{.name = "x", .unit = "rad/s", .scale = OFFSET_SCALE},
         {.name = "y", .unit = "rad/s", .scale = OFFSET_SCALE},
         {.name = "z", .unit = "rad/s", .scale = OFFSET_SCALE}}};
    constexpr std::array<telemetry::ChannelSpec, 9> CONTROL_CHANNELS{
        {{.name = "p_x", .unit = "", .scale = SHARE_SCALE},
         {.name = "p_y", .unit = "", .scale = SHARE_SCALE},
         {.name = "p_z", .unit = "", .scale = SHARE_SCALE},
         {.name = "i_x", .unit = "", .scale = FINE_SHARE_SCALE},
         {.name = "i_y", .unit = "", .scale = FINE_SHARE_SCALE},
         {.name = "i_z", .unit = "", .scale = FINE_SHARE_SCALE},
         {.name = "d_x", .unit = "", .scale = FINE_SHARE_SCALE},
         {.name = "d_y", .unit = "", .scale = FINE_SHARE_SCALE},
         {.name = "d_z", .unit = "", .scale = FINE_SHARE_SCALE}}};
    constexpr std::array<telemetry::ChannelSpec, 2> LOOP_CHANNELS{
        {{.name = "period", .unit = "us", .scale = 1.0F},
         {.name = "latency", .unit = "us", .scale = 1.0F}}};

    /** @brief A group of attitude, as it is made */
    struct ExpectedGroup
    {
        std::string_view path;                            ///< Its path
        std::span<const telemetry::ChannelSpec> channels; ///< Its channels
    };

    constexpr ExpectedGroup ANGLES{.path = "attitude.angles", .channels = ANGLE_CHANNELS};
    constexpr ExpectedGroup RATE{.path = "attitude.rate", .channels = RATE_CHANNELS};
    constexpr ExpectedGroup SETPOINT{.path = "attitude.setpoint", .channels = SETPOINT_CHANNELS};
    constexpr ExpectedGroup THRUSTS{.path = "attitude.thrusts", .channels = THRUST_CHANNELS};
    constexpr ExpectedGroup ORIENTATION{.path = "attitude.orientation",
                                        .channels = ORIENTATION_CHANNELS};
    constexpr ExpectedGroup OFFSET{.path = "attitude.offset", .channels = OFFSET_CHANNELS};
    constexpr ExpectedGroup CONTROL{.path = "attitude.control", .channels = CONTROL_CHANNELS};
    constexpr std::array GROUPS{ANGLES, RATE, SETPOINT, THRUSTS, ORIENTATION, OFFSET, CONTROL};
    /** @brief Apart from the others: its first sample is at the second attitude */
    constexpr ExpectedGroup LOOP{.path = "attitude.loop", .channels = LOOP_CHANNELS};
    /** @brief Apart from the others: published in angle only */
    constexpr ExpectedGroup WANTED{.path = "attitude.wanted.angles",
                                   .channels = std::span{ANGLE_CHANNELS}.first(2)};
    constexpr ExpectedGroup OBSERVED{.path = "attitude.observed.angles",
                                     .channels = ANGLE_CHANNELS};

    /** @brief The natural rate of the groups of attitude, in Hz */
    constexpr std::uint16_t NATURAL_HZ = 1000;

    /** @brief Check a channel of a group */
    void expectChannel(const telemetry::ChannelSpec &channel,
                       const telemetry::ChannelSpec &expected)
    {
        SCOPED_TRACE(expected.name);
        EXPECT_STREQ(channel.name, expected.name);
        EXPECT_STREQ(channel.unit, expected.unit);
        EXPECT_FLOAT_EQ(channel.scale, expected.scale);
        EXPECT_FLOAT_EQ(channel.offset, expected.offset);
    }

    /** @brief Check a group, its rate and its channels */
    void expectGroup(const telemetry::TelemetryGroup *group, const ExpectedGroup &expected)
    {
        SCOPED_TRACE(expected.path);
        ASSERT_NE(group, nullptr);
        EXPECT_EQ(group->naturalHz(), NATURAL_HZ);
        ASSERT_EQ(group->channels().size(), expected.channels.size());
        for (std::size_t i = 0; i < expected.channels.size(); ++i)
        {
            expectChannel(group->channels()[i], expected.channels[i]);
        }
    }

    /** @brief Check the angles published against those of the attitude told */
    void expectAngles(const telemetry::PublishedSample &sample, const AttitudeData &data)
    {
        EXPECT_EQ(sample.time, data.time);
        ASSERT_TRUE(data.orientation.has_value());
        const Angles angles = anglesOf(data.orientation.value_or(Quaternion{}));
        ASSERT_EQ(sample.values.size(), 3U);
        EXPECT_NEAR(sample.values[0], angles.roll, ANGLE_SCALE);
        EXPECT_NEAR(sample.values[1], angles.pitch, ANGLE_SCALE);
        EXPECT_NEAR(sample.values[2], angles.heading, ANGLE_SCALE);
    }

    /** @brief Check the rate published against that of the attitude told */
    void expectRate(const telemetry::PublishedSample &sample, const AttitudeData &data)
    {
        EXPECT_EQ(sample.time, data.time);
        ASSERT_TRUE(data.angularRate.has_value());
        const Vector3 rate = data.angularRate.value_or(Vector3{});
        ASSERT_EQ(sample.values.size(), 3U);
        EXPECT_NEAR(sample.values[0], rate.x, RATE_SCALE);
        EXPECT_NEAR(sample.values[1], rate.y, RATE_SCALE);
        EXPECT_NEAR(sample.values[2], rate.z, RATE_SCALE);
    }

    /** @brief Check the setpoint published, at the time of the attitude told with it */
    void expectSetpoint(const telemetry::PublishedSample &sample,
                        const AttitudeData &data,
                        const RateSetpoint &expected)
    {
        EXPECT_EQ(sample.time, data.time);
        ASSERT_EQ(sample.values.size(), 4U);
        EXPECT_NEAR(sample.values[0], expected.rate.x, RATE_SCALE);
        EXPECT_NEAR(sample.values[1], expected.rate.y, RATE_SCALE);
        EXPECT_NEAR(sample.values[2], expected.rate.z, RATE_SCALE);
        EXPECT_NEAR(sample.values[3], expected.throttle, SHARE_SCALE);
    }

    /** @brief Check the thrusts published, at the time of the attitude told with them */
    void expectThrusts(const telemetry::PublishedSample &sample,
                       const AttitudeData &data,
                       const esc::EscCommands &expected)
    {
        EXPECT_EQ(sample.time, data.time);
        ASSERT_EQ(sample.values.size(), expected.size());
        for (std::size_t i = 0; i < expected.size(); ++i)
        {
            EXPECT_NEAR(sample.values[i], expected.at(i), SHARE_SCALE) << i;
        }
    }

    /** @brief Check that two vectors are the same, or both absent */
    void expectSameVector(const std::optional<Vector3> &actual,
                          const std::optional<Vector3> &expected)
    {
        ASSERT_EQ(actual.has_value(), expected.has_value());
        const Vector3 found = actual.value_or(Vector3{});
        const Vector3 wanted = expected.value_or(Vector3{});
        EXPECT_EQ(found.x, wanted.x);
        EXPECT_EQ(found.y, wanted.y);
        EXPECT_EQ(found.z, wanted.z);
    }

    /** @brief Check that two attitudes are the same */
    void expectSameAttitude(const AttitudeData &actual, const AttitudeData &expected)
    {
        EXPECT_EQ(actual.state, expected.state);
        EXPECT_EQ(actual.time, expected.time);
        EXPECT_EQ(actual.heading, expected.heading);
        expectSameVector(actual.angularRate, expected.angularRate);
        ASSERT_EQ(actual.orientation.has_value(), expected.orientation.has_value());
        const Quaternion found = actual.orientation.value_or(Quaternion{});
        const Quaternion wanted = expected.orientation.value_or(Quaternion{});
        EXPECT_EQ(found.w, wanted.w);
        expectSameVector(Vector3{.x = found.x, .y = found.y, .z = found.z},
                         Vector3{.x = wanted.x, .y = wanted.y, .z = wanted.z});
    }

    /** @brief The four motors stopped */
    constexpr esc::EscCommands STOPS{0.0F, 0.0F, 0.0F, 0.0F};

    /** @brief A throttle of a half, and no turn wanted */
    constexpr RateSetpoint HALF_THROTTLE{.rate = {}, .throttle = 0.5F};

    /** @brief The same, and a turn wanted around X, at 1 rad/s */
    constexpr RateSetpoint TURN{.rate = {.x = 1.0F, .y = 0.0F, .z = 0.0F}, .throttle = 0.5F};

    /** @brief Two leans wanted, the right side and the nose down, at a throttle of a half */
    constexpr AngleSetpoint LEAN{.aroundX = 0.1F, .aroundY = 0.2F, .throttle = 0.5F};

    /** @brief A drone that turns around its three axes, in rad/s */
    constexpr Vector3 SPIN{.x = 1.0F, .y = -0.5F, .z = 0.2F};

    /** @brief What a still drone is sent for TURN by the first sample of the control: its
     *         proportional part alone, the right motors down and the left ones up */
    constexpr esc::EscCommands FIRST_OF_TURN{0.5F - PROPORTIONAL_GAINS.x,
                                             0.5F + PROPORTIONAL_GAINS.x,
                                             0.5F + PROPORTIONAL_GAINS.x,
                                             0.5F - PROPORTIONAL_GAINS.x};

    /** @brief Check that the thrusts given to a filter are the commands sent, in the order of the
     *         outputs */
    void expectSame(const motor::MotorThrusts &actual, const esc::EscCommands &expected)
    {
        EXPECT_EQ(actual.frontRight, expected.at(0));
        EXPECT_EQ(actual.rearLeft, expected.at(1));
        EXPECT_EQ(actual.frontLeft, expected.at(2));
        EXPECT_EQ(actual.rearRight, expected.at(3));
    }

    /** @brief Check that two filters were given the same samples */
    void expectSameSamples(const std::vector<FilterSample> &actual,
                           const std::vector<FilterSample> &expected)
    {
        ASSERT_EQ(actual.size(), expected.size());
        for (std::size_t i = 0; i < expected.size(); ++i)
        {
            SCOPED_TRACE(i);
            expectSameVector(actual[i].angularRate, expected[i].angularRate);
            expectSameVector(actual[i].acceleration, expected[i].acceleration);
            EXPECT_EQ(actual[i].span, expected[i].span);
            expectSame(actual[i].thrusts,
                       {expected[i].thrusts.frontRight,
                        expected[i].thrusts.rearLeft,
                        expected[i].thrusts.frontLeft,
                        expected[i].thrusts.rearRight});
            EXPECT_EQ(actual[i].hasTakenOff, expected[i].hasTakenOff);
        }
    }

    /** @brief How far a command may be from the one expected: the offset learnt is nearly zero */
    constexpr float NEAR = 0.001F;

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class AttitudeManagerTest : public testing::Test
    {
      protected:
        /**
         * @param capacity The most events the object of attitude holds, the one handled included
         * @param observed A second filter, observed; nullptr for none
         * @param spin The way that the motors turn
         */
        explicit AttitudeManagerTest(
            std::size_t capacity = AttitudeManager::QUEUE_CAPACITY,
            AbsAttitudeFilter *observed = nullptr,
            motor::MotorSpin spin = motor::MotorSpin::FRONT_RIGHT_COUNTERCLOCKWISE)
            : m_motor(m_diag, m_esc, {.curve = 0.0F, .spin = spin}),
              m_events(capacity),
              m_manager({.system = m_system, .logical = m_logical},
                        m_diag,
                        m_telemetry.root(),
                        m_motor,
                        m_filter,
                        m_events,
                        m_listener,
                        observed)
        {
        }

        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_esc.init());
            ASSERT_TRUE(m_motor.init());
            ASSERT_TRUE(m_manager.init());
            // Nothing runs before turn(), the start of the object included.
            m_events.start(m_manager);
            m_telemetry.turnOn();
        }

        /** @brief imu tells a new state */
        void imuIs(ImuState state)
        {
            m_manager.onImuData(m_imu.change(state));
        }

        /** @brief imu tells a sample, a millisecond after the last one */
        void sample(const Vector3 &rate, const Vector3 &acceleration)
        {
            m_manager.onImuData(m_imu.sample(rate, acceleration));
        }

        /** @brief imu tells a turn of the compass */
        void field(const Vector3 &value)
        {
            m_manager.onCompassData(m_imu.compass(CompassState::MEASURING, value));
        }

        /** @brief Run the object of attitude until it has nothing left to handle */
        void turn()
        {
            m_events.runUntilIdle();
        }

        /** @brief Samples of a still drone, a turn each, with no field */
        void still(std::uint32_t samples)
        {
            for (std::uint32_t k = 0; k < samples; ++k)
            {
                sample({}, m_acceleration);
                turn();
            }
        }

        /** @brief The IMU measures: the samples of a start, a turn each, a field every
         *         COMPASS_EVERY */
        void measuring(const Vector3 &north = LEVEL_FIELD)
        {
            imuIs(ImuState::MEASURING);
            turn();
            for (std::uint32_t k = 1; k <= AttitudeEstimator::START_SAMPLES; ++k)
            {
                sample({}, m_acceleration);
                if (k % COMPASS_EVERY == 0)
                {
                    field(north);
                }
                turn();
            }
        }

        /** @brief From nothing, the first orientation, the drone level and its compass reading a
         *         field */
        void ready(const Vector3 &north = LEVEL_FIELD)
        {
            imuIs(ImuState::STARTING);
            turn();
            ASSERT_EQ(last().state, AttitudeState::STARTING);
            measuring(north);
            ASSERT_EQ(last().state, AttitudeState::READY);
            ASSERT_EQ(last().heading, HeadingState::CORRECTED);
        }

        [[nodiscard]] const AttitudeData &last() const
        {
            return m_listener.last();
        }

        /** @brief READY, the motors released, and a setpoint given */
        void flying(const Setpoint &setpoint)
        {
            ready();
            m_manager.setSetpoint(setpoint);
            m_motor.release();
        }

        /** @brief The backup makes a turn, no sample having come for BACKUP_PERIOD */
        void backup()
        {
            const std::uint32_t before = m_manager.turnsWithoutSample();
            m_logical.advance(BACKUP_PERIOD);
            turn();
            ASSERT_EQ(m_manager.turnsWithoutSample(), before + 1);
        }

        /** @brief Check that what was done since the last such check, or since forgetSent(), sent
         *         the four commands once, near those expected */
        void expectSentOnce(const esc::EscCommands &expected, float tolerance = NEAR)
        {
            ASSERT_EQ(m_backend.sent.size(), 1U);
            for (std::size_t i = 0; i < expected.size(); ++i)
            {
                EXPECT_NEAR(m_backend.sent.front().at(i), expected.at(i), tolerance) << i;
            }
            forgetSent();
        }

        /** @brief Check how many samples each group published */
        void expectPublished(std::size_t count)
        {
            for (const ExpectedGroup &group : GROUPS)
            {
                EXPECT_EQ(m_telemetry.samplesOf(group.path).size(), count) << group.path;
            }
        }

        /** @return The commands sent last; there must be some */
        [[nodiscard]] esc::EscCommands lastSent() const
        {
            EXPECT_FALSE(m_backend.sent.empty());
            return m_backend.sent.empty() ? esc::EscCommands{} : m_backend.sent.back();
        }

        /** @return The sample that a group published last; there must be one */
        [[nodiscard]] telemetry::PublishedSample lastPublished(const ExpectedGroup &group)
        {
            const std::vector<telemetry::PublishedSample> samples =
                m_telemetry.samplesOf(group.path);
            EXPECT_FALSE(samples.empty()) << group.path;
            return samples.empty() ? telemetry::PublishedSample{} : samples.back();
        }

        /** @brief Forget what was sent */
        void forgetSent()
        {
            m_backend.sent.clear();
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{{.system = m_system, .logical = m_logical}, m_sink};
        RecordingAttitudeListener m_listener;
        telemetry::RecordingTelemetry m_telemetry{m_diag};
        esc::FakeEscBackend m_backend;
        esc::EscManager m_esc{m_diag, m_backend};
        /** @brief On the curve 0, a command is a thrust; the places are in the order of the
         *         outputs */
        motor::MotorManager m_motor;
        act::ao::ManualActiveObject<AttitudeEvent> m_events;
        RecordingAttitudeFilter m_filter;
        AttitudeManager m_manager;
        MadeUpImu m_imu;
        Vector3 m_acceleration{LEVEL_UP}; ///< What the drone measures while it is still
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class AttitudeManagerSmallQueueTest : public AttitudeManagerTest
    {
      protected:
        /** @brief The object of attitude holds one event: the one handled, or one waiting */
        AttitudeManagerSmallQueueTest()
            : AttitudeManagerTest(1)
        {
        }
    };

    /** @brief What a fixture gives its base, made before it */
    struct ObservedFilter
    {
        RecordingAttitudeFilter observed;
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class AttitudeManagerObservingTest : protected ObservedFilter, public AttitudeManagerTest
    {
      protected:
        /** @brief A second filter is observed */
        AttitudeManagerObservingTest()
            : AttitudeManagerTest(AttitudeManager::QUEUE_CAPACITY, &observed)
        {
        }
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class AttitudeManagerOtherWayTest : public AttitudeManagerTest
    {
      protected:
        /** @brief The motors turn the other way than those of the simulated drone */
        AttitudeManagerOtherWayTest()
            : AttitudeManagerTest(
                  AttitudeManager::QUEUE_CAPACITY, nullptr, motor::MotorSpin::FRONT_RIGHT_CLOCKWISE)
        {
        }
    };

    /** @brief A drone apart from that of a test, to compare a flight with and without a filter
     *         observed */
    class DroneApart final : public AttitudeManagerTest
    {
      public:
        explicit DroneApart(AbsAttitudeFilter *observed)
            : AttitudeManagerTest(AttitudeManager::QUEUE_CAPACITY, observed)
        {
        }

        void TestBody() override
        {
        }

        /** @brief Start, release the motors, then turn around the three axes for some samples */
        void fly(std::uint32_t samples)
        {
            SetUp();
            flying(TURN);
            for (std::uint32_t k = 0; k < samples; ++k)
            {
                sample(SPIN, LEVEL_UP);
                turn();
            }
        }

        [[nodiscard]] const std::vector<AttitudeData> &told() const
        {
            return m_listener.data;
        }

        [[nodiscard]] const std::vector<esc::EscCommands> &sent() const
        {
            return m_backend.sent;
        }

        [[nodiscard]] std::size_t observedSamples()
        {
            return m_telemetry.samplesOf(OBSERVED.path).size();
        }

        [[nodiscard]] std::size_t warnings() const
        {
            return m_sink.linesWith({"WARN", "attitude: the observed filter gives no number"});
        }
    };

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the counts,
    // the durations and the limits are the cases themselves, each read where it is used

    TEST_F(AttitudeManagerTest, NothingIsCalculatedInTheCallOfImu)
    {
        ready();
        const std::size_t told = m_listener.data.size();

        sample({}, LEVEL_UP);

        EXPECT_EQ(m_listener.data.size(), told);
        EXPECT_EQ(m_events.pending(), 1U);

        turn();

        ASSERT_EQ(m_listener.data.size(), told + 1);
        EXPECT_EQ(last().time, m_imu.time);
    }

    TEST_F(AttitudeManagerTest, ASampleThatComesDuringATurnGetsItsOwn)
    {
        ready();
        const std::size_t told = m_listener.data.size();
        // The thread of imu, of a higher priority, comes in once the turn has taken its deposit.
        m_logical.beforeNextStartOrStop(act::foundation::PointerCallback<>::Of([this] {
            sample({}, LEVEL_UP);
            EXPECT_EQ(m_events.pending(), 2U);
        }));
        sample({}, LEVEL_UP);

        turn();

        EXPECT_EQ(m_listener.data.size(), told + 2);
        EXPECT_EQ(last().time, m_imu.time);
        EXPECT_EQ(m_manager.overwrittenSamples(), 0U);
    }

    TEST_F(AttitudeManagerTest, AFieldAsksForNoTurn)
    {
        ready();

        field(LEVEL_FIELD);

        EXPECT_EQ(m_events.pending(), 0U);
    }

    TEST_F(AttitudeManagerTest, TheListenerIsToldOnceTheFieldIsGiven)
    {
        ready();
        still(AttitudeEstimator::DRIFTING_SAMPLES);
        ASSERT_EQ(last().heading, HeadingState::DRIFTING);
        // The logs show at once that a field is accepted; the attitude told, at the next sample.
        std::size_t corrected = 0;
        m_listener.duringCall = [&] {
            corrected = m_sink.linesWith({"the heading is corrected by the compass"});
        };
        sample({}, LEVEL_UP);
        field(LEVEL_FIELD);

        turn();

        EXPECT_EQ(corrected, 1U);
        EXPECT_EQ(last().time, m_imu.time);
    }

    TEST_F(AttitudeManagerTest, AFieldIsGivenOnce)
    {
        ready();
        sample({}, LEVEL_UP);
        field(LEVEL_FIELD);
        turn();

        // A field given again at each turn would keep the heading corrected.
        still(AttitudeEstimator::DRIFTING_SAMPLES - 1);
        EXPECT_EQ(last().heading, HeadingState::CORRECTED);
        still(1);
        EXPECT_EQ(last().heading, HeadingState::DRIFTING);
    }

    TEST_F(AttitudeManagerTest, ALateTurnCoversTheWholeSpan)
    {
        ready();
        for (int k = 0; k < 5; ++k)
        {
            sample({.x = 1.0F, .y = 0.0F, .z = 0.0F}, LEVEL_UP);
        }
        EXPECT_EQ(m_events.pending(), 1U);
        EXPECT_EQ(m_manager.overwrittenSamples(), 4U);

        turn();

        // 5 ms at 1 rad/s.
        EXPECT_NEAR(m_listener.lastAngles().roll, 0.286F, 0.02F);
    }

    TEST_F(AttitudeManagerTest, AChangeOfStateWrittenOverIsNotASample)
    {
        imuIs(ImuState::MEASURING);
        sample({}, LEVEL_UP);
        turn();

        EXPECT_EQ(m_manager.overwrittenSamples(), 0U);
        ASSERT_EQ(m_listener.data.size(), 1U);
        EXPECT_EQ(last().state, AttitudeState::STARTING);
    }

    TEST_F(AttitudeManagerTest, OnlyASampleWithValuesIsCountedOnceWrittenOver)
    {
        imuIs(ImuState::MEASURING);
        turn();
        m_manager.onImuData(m_imu.emptySample());
        sample({}, LEVEL_UP);
        EXPECT_EQ(m_manager.overwrittenSamples(), 0U);

        // Whatever writes over it.
        imuIs(ImuState::LOST);
        EXPECT_EQ(m_manager.overwrittenSamples(), 1U);
    }

    TEST_F(AttitudeManagerTest, TheLoopBeatsWithoutTheImu)
    {
        // The start of the object only.
        turn();
        m_logical.advance(BACKUP_PERIOD - milliseconds{1});
        EXPECT_EQ(m_events.pending(), 0U);

        m_logical.advance(milliseconds{1});
        turn();
        EXPECT_EQ(m_manager.turnsWithoutSample(), 1U);

        for (int k = 0; k < 2; ++k)
        {
            m_logical.advance(BACKUP_PERIOD);
            turn();
        }
        EXPECT_EQ(m_manager.turnsWithoutSample(), 3U);
        EXPECT_TRUE(m_listener.data.empty());
    }

    TEST_F(AttitudeManagerTest, TheSamplesHoldTheBackupOff)
    {
        imuIs(ImuState::MEASURING);
        turn();
        for (int k = 0; k < 50; ++k)
        {
            m_logical.advance(milliseconds{1});
            // The backup did not post: it would take the sample, and not be counted.
            EXPECT_EQ(m_events.pending(), 0U);
            sample({}, LEVEL_UP);
            turn();
        }
        EXPECT_EQ(m_manager.turnsWithoutSample(), 0U);
    }

    TEST_F(AttitudeManagerTest, ASampleThatComesWithTheBackupIsUsedOnce)
    {
        ready();
        const std::size_t told = m_listener.data.size();
        m_logical.advance(BACKUP_PERIOD);
        sample({}, LEVEL_UP);
        EXPECT_EQ(m_events.pending(), 2U);

        turn();

        EXPECT_EQ(m_listener.data.size(), told + 1);
        EXPECT_EQ(m_manager.turnsWithoutSample(), 0U);

        // That turn started the backup again.
        m_logical.advance(BACKUP_PERIOD - milliseconds{1});
        EXPECT_EQ(m_events.pending(), 0U);
        m_logical.advance(milliseconds{1});
        EXPECT_EQ(m_events.pending(), 1U);
    }

    TEST_F(AttitudeManagerTest, ABackupThatComesAfterTheSampleIsDropped)
    {
        ready();
        const std::size_t told = m_listener.data.size();
        sample({}, LEVEL_UP);
        m_logical.advance(BACKUP_PERIOD);
        EXPECT_EQ(m_events.pending(), 2U);

        turn();

        EXPECT_EQ(m_listener.data.size(), told + 1);
        EXPECT_EQ(m_manager.turnsWithoutSample(), 0U);
    }

    TEST_F(AttitudeManagerTest, TheQueueHoldsTheEventsOfTurnsLongerThanTheBackup)
    {
        ready();
        // The backup is about to fire as the first turn starts, and each turn lasts longer than it:
        // the call of its own start comes before its end.
        m_logical.advance(BACKUP_PERIOD - milliseconds{1});
        std::size_t mostPending = 0;
        m_listener.duringCall = [&] {
            m_logical.advance(BACKUP_PERIOD);
            mostPending = std::max(mostPending, m_events.pending());
        };
        sample({}, LEVEL_UP);
        // Once the wake-up is cleared, before the turn starts the backup again: imu, then the
        // backup.
        m_logical.beforeNextStartOrStop(act::foundation::PointerCallback<>::Of([this] {
            sample({}, LEVEL_UP);
            m_logical.advance(milliseconds{1});
        }));
        ASSERT_TRUE(m_events.runOne());
        // The next wake-up, the call that came before the turn started the backup, and its own.
        EXPECT_EQ(m_events.pending(), 3U);

        // The next turn, with those two calls still behind it, gets a wake-up and a call more.
        m_logical.beforeNextStartOrStop(
            act::foundation::PointerCallback<>::Of([this] { sample({}, LEVEL_UP); }));
        ASSERT_TRUE(m_events.runOne());

        EXPECT_EQ(mostPending, 5U);
        EXPECT_EQ(m_events.refusedCount(), 0U);
    }

    TEST_F(AttitudeManagerTest, TheImuLostThenBack)
    {
        ready();
        imuIs(ImuState::LOST);
        turn();
        EXPECT_EQ(last().state, AttitudeState::LOST);
        const std::size_t told = m_listener.data.size();

        for (int k = 0; k < 3; ++k)
        {
            m_logical.advance(BACKUP_PERIOD);
            turn();
        }
        EXPECT_EQ(m_manager.turnsWithoutSample(), 3U);
        EXPECT_EQ(m_listener.data.size(), told);

        measuring();
        EXPECT_EQ(last().state, AttitudeState::READY);
    }

    TEST_F(AttitudeManagerSmallQueueTest, AWakeUpRefusedIsPostedAtTheNextOne)
    {
        // The backup fills the queue: the wake-up is refused, and counted by the object.
        turn();
        m_logical.advance(BACKUP_PERIOD);
        imuIs(ImuState::STARTING);
        EXPECT_EQ(m_events.refusedCount(), 1U);

        // The turn of the backup takes the deposit.
        turn();
        ASSERT_EQ(m_listener.data.size(), 1U);
        EXPECT_EQ(last().state, AttitudeState::STARTING);
        EXPECT_EQ(m_manager.turnsWithoutSample(), 0U);

        // The flag of the wake-up refused was cleared: the next one is posted.
        imuIs(ImuState::MEASURING);
        EXPECT_EQ(m_events.pending(), 1U);
    }

    TEST_F(AttitudeManagerTest, MakesItsGroups)
    {
        for (const ExpectedGroup &expected : GROUPS)
        {
            expectGroup(m_telemetry.group(expected.path), expected);
        }
    }

    TEST_F(AttitudeManagerTest, MakesTheGroupOfTheTimes)
    {
        expectGroup(m_telemetry.group(LOOP.path), LOOP);
    }

    TEST_F(AttitudeManagerTest, MakesTheWantedGroup)
    {
        expectGroup(m_telemetry.group(WANTED.path), WANTED);
    }

    TEST_F(AttitudeManagerTest, AnglesAskForRates)
    {
        flying(AngleSetpoint{.aroundX = 0.1F, .throttle = 0.5F});

        still(2); // the first turn is the one of the take-off

        expectSetpoint(lastPublished(SETPOINT),
                       last(),
                       {.rate = {.x = ANGLE_GAIN * 0.1F, .y = 0.0F, .z = 0.0F}, .throttle = 0.5F});
        // The right side down: the left motors push more.
        const esc::EscCommands sent = lastSent();
        EXPECT_GT(sent.at(1), sent.at(0) + NEAR);
        EXPECT_GT(sent.at(2), sent.at(3) + NEAR);
    }

    TEST_F(AttitudeManagerTest, TheLeanOfTheDroneCounts)
    {
        // The nose 60 degrees to the left of the east, then the right side down by 0.3 rad.
        const Quaternion orientation = product(fromRotation({.x = 0.0F, .y = 0.0F, .z = 1.047F}),
                                               fromRotation({.x = 0.3F, .y = 0.0F, .z = 0.0F}));
        m_acceleration = rotate(inverse(orientation), LEVEL_UP);
        ready(rotate(inverse(orientation), {.x = 0.0F, .y = 21.0F, .z = -43.0F}));
        m_motor.release();

        for (const float asked : {0.0F, 0.3F, 0.4F})
        {
            SCOPED_TRACE(asked);
            m_manager.setSetpoint(AngleSetpoint{.aroundX = asked, .throttle = 0.5F});
            still(2); // the first turn is the one of the take-off

            const telemetry::PublishedSample rates = lastPublished(SETPOINT);
            ASSERT_EQ(rates.values.size(), 4U);
            EXPECT_NEAR(rates.values[0], ANGLE_GAIN * (asked - 0.3F), 0.02F);
            EXPECT_NEAR(rates.values[1], 0.0F, 0.02F);
            EXPECT_NEAR(rates.values[2], 0.0F, 0.02F);
        }
    }

    TEST_F(AttitudeManagerTest, TheYawFlownCounts)
    {
        const Quaternion orientation = fromRotation({.x = 0.5F, .y = 0.0F, .z = 0.0F});
        m_acceleration = rotate(inverse(orientation), LEVEL_UP);
        ready(rotate(inverse(orientation), {.x = 0.0F, .y = 21.0F, .z = -43.0F}));
        m_manager.setSetpoint(
            AngleSetpoint{.aroundX = 0.5F, .aroundVertical = 1.0F, .throttle = 0.5F});
        m_motor.release();
        still(2);

        // Not yawing yet, the drone keeps its lean by turning around nothing else.
        const telemetry::PublishedSample rates = lastPublished(SETPOINT);
        ASSERT_EQ(rates.values.size(), 4U);
        EXPECT_NEAR(rates.values[1], 0.0F, 0.02F);
        EXPECT_NEAR(rates.values[2], std::cos(0.5F), 0.02F);

        sample({.x = 0.0F, .y = 0.0F, .z = std::cos(0.5F)}, m_acceleration);
        turn();
        EXPECT_NEAR(lastPublished(SETPOINT).values.at(1), std::sin(0.5F), 0.02F);
    }

    TEST_F(AttitudeManagerTest, NoMotorSpeedsUpOnTheGround)
    {
        // Landed on a slope of 0.1 rad: the drone cannot level itself, and its integral grew as it
        // touched the ground. Then the throttle is down.
        flying(AngleSetpoint{.aroundX = 0.1F, .throttle = 0.15F});
        still(500);
        EXPECT_GT(lastSent().at(1), 0.20F);
        m_manager.setSetpoint(AngleSetpoint{.aroundX = 0.1F, .throttle = 0.0F});
        still(4000);

        // The idle, and the proportional alone on the low side.
        forgetSent();
        still(1);
        const float low = IDLE_THRUST + (2.0F * PROPORTIONAL_GAINS.x * ANGLE_GAIN * 0.1F);
        expectSentOnce({IDLE_THRUST, low, low, IDLE_THRUST});
    }

    TEST_F(AttitudeManagerTest, TheIntegralGoesOnInFlight)
    {
        flying(AngleSetpoint{.aroundX = 0.1F, .throttle = 0.5F});
        still(200);
        const float before = lastSent().at(1);
        still(200);
        EXPECT_GT(lastSent().at(1), before + (10.0F * NEAR));

        // In acro, with no throttle too: a flip is made so.
        m_manager.setSetpoint(RateSetpoint{.rate = {.x = 0.2F, .y = 0.0F, .z = 0.0F}});
        still(200);
        const float inAcro = lastSent().at(1);
        still(200);
        EXPECT_GT(lastSent().at(1), inAcro + NEAR);
    }

    TEST_F(AttitudeManagerTest, PublishesTheWantedAnglesOfTheTurn)
    {
        flying(LEAN);
        still(1);

        const telemetry::PublishedSample wanted = lastPublished(WANTED);
        EXPECT_EQ(wanted.time, last().time);
        ASSERT_EQ(wanted.values.size(), 2U);
        EXPECT_NEAR(wanted.values[0], 5.730F, ANGLE_SCALE);
        // The nose down: its pitch is negative, as in attitude.angles.
        EXPECT_NEAR(wanted.values[1], -11.459F, ANGLE_SCALE);
    }

    TEST_F(AttitudeManagerTest, NoWantedAnglesWithRates)
    {
        flying(TURN);
        still(10);
        EXPECT_TRUE(m_telemetry.samplesOf(WANTED.path).empty());

        m_manager.setSetpoint(LEAN);
        still(1);
        EXPECT_EQ(m_telemetry.samplesOf(WANTED.path).size(), 1U);

        m_manager.setSetpoint(TURN);
        still(1);
        EXPECT_EQ(m_telemetry.samplesOf(WANTED.path).size(), 1U);
        expectSetpoint(lastPublished(SETPOINT), last(), TURN);
    }

    TEST_F(AttitudeManagerTest, ACutInAngleForgetsTheTakeOff)
    {
        flying(LEAN);
        still(10);
        m_motor.cut();
        still(1);
        // On a slope, say: the drone does not lean as asked, and the throttle is down.
        m_manager.setSetpoint(AngleSetpoint{.aroundX = 0.4F, .throttle = 0.0F});
        m_motor.release();
        forgetSent();

        for (int k = 0; k < 10; ++k)
        {
            still(1);
            expectSentOnce({IDLE_THRUST, IDLE_THRUST, IDLE_THRUST, IDLE_THRUST});
        }
    }

    TEST_F(AttitudeManagerTest, ALossInAngleStopsTheMotors)
    {
        flying(LEAN);
        still(10);
        const std::size_t before = m_telemetry.samplesOf(WANTED.path).size();
        forgetSent();

        imuIs(ImuState::LOST);
        turn();

        ASSERT_EQ(last().state, AttitudeState::LOST);
        expectSentOnce(STOPS, 0.0F);
        EXPECT_EQ(m_telemetry.samplesOf(WANTED.path).size(), before);
    }

    TEST_F(AttitudeManagerTest, PublishesEachAttitudeReady)
    {
        ready();
        // Turned, so that no angle and no rate is zero.
        for (int k = 0; k < 100; ++k)
        {
            sample({.x = 1.0F, .y = 0.5F, .z = -0.5F}, LEVEL_UP);
            turn();
        }
        const std::size_t angles = m_telemetry.samplesOf(ANGLES.path).size();
        const std::size_t rate = m_telemetry.samplesOf(RATE.path).size();

        sample({.x = 1.0F, .y = 0.5F, .z = -0.5F}, LEVEL_UP);
        turn();

        const std::vector<telemetry::PublishedSample> anglesAfter =
            m_telemetry.samplesOf(ANGLES.path);
        const std::vector<telemetry::PublishedSample> rateAfter = m_telemetry.samplesOf(RATE.path);
        ASSERT_EQ(anglesAfter.size(), angles + 1);
        ASSERT_EQ(rateAfter.size(), rate + 1);
        EXPECT_EQ(last().time, m_imu.time);
        expectAngles(anglesAfter.back(), last());
        expectRate(rateAfter.back(), last());
    }

    TEST_F(AttitudeManagerTest, PublishesNothingUnlessReady)
    {
        imuIs(ImuState::STARTING);
        turn();
        ASSERT_EQ(last().state, AttitudeState::STARTING);
        expectPublished(0);

        measuring();
        ASSERT_EQ(last().state, AttitudeState::READY);
        const std::size_t ready = m_telemetry.samplesOf(ANGLES.path).size();
        EXPECT_GT(ready, 0U);
        expectPublished(ready);

        imuIs(ImuState::LOST);
        turn();
        ASSERT_EQ(last().state, AttitudeState::LOST);
        expectPublished(ready);

        measuring();
        ASSERT_EQ(last().state, AttitudeState::READY);
        const std::size_t readyAgain = m_telemetry.samplesOf(ANGLES.path).size();
        EXPECT_GT(readyAgain, ready);
        expectPublished(readyAgain);
    }

    TEST_F(AttitudeManagerTest, ATurnOfTheBackupPublishesNothing)
    {
        flying(HALF_THROTTLE);
        const std::size_t before = m_telemetry.samplesOf(ANGLES.path).size();

        backup();

        expectPublished(before);
    }

    TEST_F(AttitudeManagerTest, AHeadingOfZeroIsReadBack)
    {
        ready();

        const std::vector<telemetry::PublishedSample> angles = m_telemetry.samplesOf(ANGLES.path);
        ASSERT_FALSE(angles.empty());
        EXPECT_NEAR(m_listener.lastAngles().heading, 0.0F, 0.001F);
        EXPECT_NEAR(angles.back().values.at(2), 0.0F, ANGLE_SCALE);
    }

    TEST_F(AttitudeManagerTest, AHeadingJustUnderAWholeTurnIsReadBack)
    {
        // The nose 0.01 degree to the west of the north: the field is as much to its right.
        constexpr float HEADING = 359.99F;
        constexpr float RADIANS_PER_DEGREE = std::numbers::pi_v<float> / 180.0F;
        ready({.x = LEVEL_FIELD.x * std::cos(HEADING * RADIANS_PER_DEGREE),
               .y = LEVEL_FIELD.x * std::sin(HEADING * RADIANS_PER_DEGREE),
               .z = LEVEL_FIELD.z});

        const std::vector<telemetry::PublishedSample> angles = m_telemetry.samplesOf(ANGLES.path);
        ASSERT_FALSE(angles.empty());
        EXPECT_NEAR(m_listener.lastAngles().heading, HEADING, 0.001F);
        EXPECT_NEAR(angles.back().values.at(2), HEADING, ANGLE_SCALE);
    }

    TEST_F(AttitudeManagerTest, TellsTheListenerFirst)
    {
        ready();
        const std::size_t before = m_telemetry.samplesOf(ANGLES.path).size();
        ASSERT_EQ(m_telemetry.samplesOf(RATE.path).size(), before);
        // What is published at each call of the listener.
        std::vector<std::size_t> angles;
        std::vector<std::size_t> rate;
        m_listener.duringCall = [&] {
            angles.push_back(m_telemetry.samplesOf(ANGLES.path).size());
            rate.push_back(m_telemetry.samplesOf(RATE.path).size());
        };

        sample({}, LEVEL_UP);
        turn();

        // One call, before the attitude it tells goes out.
        EXPECT_EQ(angles, (std::vector<std::size_t>{before}));
        EXPECT_EQ(rate, (std::vector<std::size_t>{before}));
        EXPECT_EQ(m_telemetry.samplesOf(ANGLES.path).size(), before + 1);
        EXPECT_EQ(m_telemetry.samplesOf(RATE.path).size(), before + 1);
    }

    TEST_F(AttitudeManagerTest, EachSampleSendsItsThrusts)
    {
        flying(HALF_THROTTLE);
        forgetSent();

        for (int k = 0; k < 20; ++k)
        {
            still(1);
            expectSentOnce({0.5F, 0.5F, 0.5F, 0.5F});
        }
    }

    TEST_F(AttitudeManagerTest, StopsUntilReady)
    {
        m_manager.setSetpoint(HALF_THROTTLE);
        m_motor.release();

        // From the power-up on, the IMU silent.
        turn();
        backup();
        expectSentOnce(STOPS, 0.0F);
        for (const ImuState state : {ImuState::STARTING, ImuState::MEASURING})
        {
            imuIs(state);
            turn();
            expectSentOnce(STOPS, 0.0F);
        }
        for (std::uint32_t k = 1; k < AttitudeEstimator::START_SAMPLES; ++k)
        {
            still(1);
            expectSentOnce(STOPS, 0.0F);
        }
        backup();
        ASSERT_EQ(last().state, AttitudeState::STARTING);
        expectSentOnce(STOPS, 0.0F);

        still(1);
        ASSERT_EQ(last().state, AttitudeState::READY);
        expectSentOnce({0.5F, 0.5F, 0.5F, 0.5F});
    }

    TEST_F(AttitudeManagerTest, StopsOnceLost)
    {
        flying(HALF_THROTTLE);
        forgetSent();
        still(1);
        expectSentOnce({0.5F, 0.5F, 0.5F, 0.5F});

        imuIs(ImuState::LOST);
        turn();
        ASSERT_EQ(last().state, AttitudeState::LOST);
        expectSentOnce(STOPS, 0.0F);

        for (int k = 0; k < 3; ++k)
        {
            backup();
            expectSentOnce(STOPS, 0.0F);
        }
    }

    TEST_F(AttitudeManagerTest, TheFilterIsGivenTheThrustsOfTheTurnBefore)
    {
        flying(TURN);
        still(1); // the first sample since the release: the turn before stopped the motors
        expectSame(m_filter.samples.back().thrusts, STOPS);
        const esc::EscCommands sent = lastSent();
        ASSERT_GT(sent.at(0), 0.0F);

        still(1);

        expectSame(m_filter.samples.back().thrusts, sent);
    }

    TEST_F(AttitudeManagerTest, TheFilterIsToldOfTheTakeOff)
    {
        // The throttle at 0, a yaw makes two motors push far more than at the take-off.
        flying(RateSetpoint{.rate = {.x = 0.0F, .y = 0.0F, .z = 2.0F}, .throttle = 0.0F});
        still(2);
        ASSERT_GT(m_filter.samples.back().thrusts.frontLeft, 2.0F * TAKE_OFF_THROTTLE);
        EXPECT_FALSE(m_filter.samples.back().hasTakenOff);

        m_manager.setSetpoint(HALF_THROTTLE);
        still(1); // given the turn before, still on the ground
        EXPECT_FALSE(m_filter.samples.back().hasTakenOff);
        still(1);
        EXPECT_TRUE(m_filter.samples.back().hasTakenOff);

        m_motor.cut();
        still(2);
        EXPECT_FALSE(m_filter.samples.back().hasTakenOff);
    }

    TEST_F(AttitudeManagerTest, TheBackupSendsTheSameAgain)
    {
        // A turn wanted, which the drone does not make: the control would send others.
        flying(TURN);
        still(100);
        const esc::EscCommands sent = lastSent();
        ASSERT_GT(sent.at(1), FIRST_OF_TURN.at(1) + NEAR);
        m_manager.setSetpoint({});
        forgetSent();

        backup();

        expectSentOnce(sent, 0.0F);
    }

    TEST_F(AttitudeManagerTest, ASampleWithoutValuesSendsTheSameAgain)
    {
        flying(TURN);
        still(100);
        const esc::EscCommands sent = lastSent();
        forgetSent();

        m_manager.onImuData(m_imu.emptySample());
        turn();

        expectSentOnce(sent, 0.0F);
    }

    TEST_F(AttitudeManagerTest, CutHoldsTheControlAtItsStart)
    {
        ready();
        m_manager.setSetpoint(TURN);
        forgetSent();
        for (int k = 0; k < 1000; ++k)
        {
            still(1);
            expectSentOnce(STOPS, 0.0F);
        }

        m_motor.release();
        still(1);

        expectSentOnce(FIRST_OF_TURN);
    }

    TEST_F(AttitudeManagerTest, ACutForgetsTheFlight)
    {
        flying(TURN);
        still(1000);
        // The integral of a second.
        ASSERT_GT(lastSent().at(1), FIRST_OF_TURN.at(1) + 0.04F);

        m_motor.cut();
        still(1);
        m_motor.release();
        forgetSent();
        still(1);

        expectSentOnce(FIRST_OF_TURN);
    }

    TEST_F(AttitudeManagerTest, AReleaseWithoutASampleTurnsNothing)
    {
        // What was sent before the cut is not sent again.
        flying(HALF_THROTTLE);
        still(1);
        m_motor.cut();
        still(1);
        m_motor.release();
        forgetSent();

        backup();

        expectSentOnce(STOPS, 0.0F);
    }

    TEST_F(AttitudeManagerTest, ALossForgetsTheFlight)
    {
        flying(TURN);
        still(1000);

        imuIs(ImuState::LOST);
        turn();
        imuIs(ImuState::MEASURING);
        turn();
        still(AttitudeEstimator::START_SAMPLES - 1);
        forgetSent();
        still(1);

        ASSERT_EQ(last().state, AttitudeState::READY);
        expectSentOnce(FIRST_OF_TURN);
    }

    TEST_F(AttitudeManagerTest, ASetpointWakesNothing)
    {
        flying(HALF_THROTTLE);
        forgetSent();

        m_manager.setSetpoint(TURN);

        EXPECT_EQ(m_events.pending(), 0U);
        EXPECT_TRUE(m_backend.sent.empty());

        // The last one wins.
        m_manager.setSetpoint(HALF_THROTTLE);
        still(1);
        expectSentOnce({0.5F, 0.5F, 0.5F, 0.5F});
    }

    TEST_F(AttitudeManagerTest, TheLastAttitudeIsThatTold)
    {
        expectSameAttitude(m_manager.lastAttitude(), AttitudeData{});
        // In the call of the listener too.
        m_listener.duringCall = [this] { expectSameAttitude(m_manager.lastAttitude(), last()); };

        ready();
        sample({.x = 1.0F, .y = 0.5F, .z = -0.5F}, LEVEL_UP);
        turn();
        ASSERT_EQ(last().time, m_imu.time);
        expectSameAttitude(m_manager.lastAttitude(), last());

        // A turn that tells nothing keeps it.
        backup();
        expectSameAttitude(m_manager.lastAttitude(), last());

        imuIs(ImuState::LOST);
        turn();
        ASSERT_EQ(last().state, AttitudeState::LOST);
        expectSameAttitude(m_manager.lastAttitude(), last());
    }

    TEST_F(AttitudeManagerTest, TheThrustsAreSentBeforeTheListenerIsTold)
    {
        flying(HALF_THROTTLE);
        forgetSent();
        std::size_t sent = 0;
        m_listener.duringCall = [&] { sent = m_backend.sent.size(); };

        still(1);

        EXPECT_EQ(sent, 1U);
    }

    TEST_F(AttitudeManagerTest, PublishesTheControl)
    {
        constexpr RateSetpoint EVERY_AXIS{.rate = {.x = 1.0F, .y = -2.0F, .z = 0.25F},
                                          .throttle = 0.4F};
        ready();
        m_manager.setSetpoint(EVERY_AXIS);

        // Cut: what is wanted, and the stops.
        still(1);
        expectSetpoint(lastPublished(SETPOINT), last(), EVERY_AXIS);
        expectThrusts(lastPublished(THRUSTS), last(), STOPS);
        const std::size_t before = m_telemetry.samplesOf(THRUSTS.path).size();

        // Released: what is sent, four thrusts apart from each other.
        m_motor.release();
        still(1);
        const esc::EscCommands sent = lastSent();
        ASSERT_GT(sent.at(2), sent.at(0) + NEAR);
        ASSERT_GT(sent.at(0), sent.at(3) + NEAR);
        ASSERT_GT(sent.at(3), sent.at(1) + NEAR);
        expectPublished(before + 1);
        expectSetpoint(lastPublished(SETPOINT), last(), EVERY_AXIS);
        expectThrusts(lastPublished(THRUSTS), last(), sent);
    }

    TEST_F(AttitudeManagerTest, PublishesTheOrientationAndTheOffset)
    {
        ready();
        // Off level by a little, so that the filter learns an offset.
        m_acceleration = {.x = 0.3F, .y = -0.2F, .z = LEVEL_UP.z};
        still(1000);

        const telemetry::PublishedSample orientation = lastPublished(ORIENTATION);
        EXPECT_EQ(orientation.time, last().time);
        const Quaternion told = last().orientation.value_or(Quaternion{});
        ASSERT_EQ(orientation.values.size(), 4U);
        EXPECT_NEAR(orientation.values[0], told.w, QUATERNION_SCALE);
        EXPECT_NEAR(orientation.values[1], told.x, QUATERNION_SCALE);
        EXPECT_NEAR(orientation.values[2], told.y, QUATERNION_SCALE);
        EXPECT_NEAR(orientation.values[3], told.z, QUATERNION_SCALE);

        const telemetry::PublishedSample offset = lastPublished(OFFSET);
        EXPECT_EQ(offset.time, last().time);
        const Vector3 learnt = m_manager.learntOffset();
        ASSERT_GT(std::fabs(learnt.x), 10.0F * OFFSET_SCALE);
        ASSERT_EQ(offset.values.size(), 3U);
        EXPECT_NEAR(offset.values[0], learnt.x, OFFSET_SCALE);
        EXPECT_NEAR(offset.values[1], learnt.y, OFFSET_SCALE);
        EXPECT_NEAR(offset.values[2], learnt.z, OFFSET_SCALE);
    }

    TEST_F(AttitudeManagerTest, PublishesTheTermsOfTheControl)
    {
        ready();
        m_manager.setSetpoint(TURN);

        // Cut: the control is held at its start.
        still(1);
        const telemetry::PublishedSample cut = lastPublished(CONTROL);
        EXPECT_EQ(cut.time, last().time);
        EXPECT_EQ(cut.values, std::vector<float>(CONTROL_CHANNELS.size(), 0.0F));

        // Released, still: its proportional, then the integral that grows.
        m_motor.release();
        still(1);
        const telemetry::PublishedSample first = lastPublished(CONTROL);
        ASSERT_EQ(first.values.size(), CONTROL_CHANNELS.size());
        EXPECT_NEAR(first.values[0], PROPORTIONAL_GAINS.x, SHARE_SCALE);
        EXPECT_EQ(first.values[3], 0.0F);
        still(100);
        EXPECT_NEAR(lastPublished(CONTROL).values.at(3), 0.1F * INTEGRAL_GAINS.x, 0.0005F);

        // The roll that comes is damped.
        sample({.x = 0.5F, .y = 0.0F, .z = 0.0F}, LEVEL_UP);
        turn();
        EXPECT_LT(lastPublished(CONTROL).values.at(6), -10.0F * FINE_SHARE_SCALE);
    }

    TEST_F(AttitudeManagerTest, PublishesThePeriodAndTheLatency)
    {
        using std::chrono::microseconds;
        m_imu.time = m_logical.now();
        ready();
        const std::size_t ready = m_telemetry.samplesOf(ANGLES.path).size();
        EXPECT_EQ(m_telemetry.samplesOf(LOOP.path).size(), ready - 1);

        // The next sample, a period after the last one, is handled 250 us later.
        m_logical.advance((m_imu.time - m_logical.now()) + MadeUpImu::PERIOD + microseconds{250});
        turn();
        still(1);

        const telemetry::PublishedSample times = lastPublished(LOOP);
        EXPECT_EQ(times.time, last().time);
        EXPECT_EQ(times.values, (std::vector<float>{1000.0F, 250.0F}));
    }

    TEST_F(AttitudeManagerTest, ALossStartsThePeriodsAgain)
    {
        ready();
        imuIs(ImuState::LOST);
        turn();
        const std::size_t before = m_telemetry.samplesOf(LOOP.path).size();
        const std::size_t attitudes = m_telemetry.samplesOf(ANGLES.path).size();

        measuring();

        const std::size_t since = m_telemetry.samplesOf(ANGLES.path).size() - attitudes;
        ASSERT_GT(since, 0U);
        EXPECT_EQ(m_telemetry.samplesOf(LOOP.path).size(), before + since - 1);
    }

    TEST_F(AttitudeManagerTest, YawsByTheMotorsThatTurnClockwise)
    {
        flying(RateSetpoint{.rate = {.x = 0.0F, .y = 0.0F, .z = 1.0F}, .throttle = 0.5F});
        still(1);
        const esc::EscCommands sent = lastSent();
        EXPECT_GT(sent.at(2), sent.at(0) + NEAR);
        EXPECT_GT(sent.at(3), sent.at(1) + NEAR);
    }

    TEST_F(AttitudeManagerOtherWayTest, YawsByTheMotorsThatTurnClockwise)
    {
        flying(RateSetpoint{.rate = {.x = 0.0F, .y = 0.0F, .z = 1.0F}, .throttle = 0.5F});
        still(1);
        const esc::EscCommands sent = lastSent();
        EXPECT_GT(sent.at(0), sent.at(2) + NEAR);
        EXPECT_GT(sent.at(1), sent.at(3) + NEAR);
    }

    TEST_F(AttitudeManagerTest, MakesNoObservedGroupWithoutAFilter)
    {
        EXPECT_EQ(m_telemetry.group(OBSERVED.path), nullptr);
    }

    TEST_F(AttitudeManagerObservingTest, MakesTheObservedGroup)
    {
        expectGroup(m_telemetry.group(OBSERVED.path), OBSERVED);
    }

    TEST_F(AttitudeManagerObservingTest, AnObservedFilterIsGivenTheSameCalls)
    {
        flying(TURN);
        for (std::uint32_t k = 1; k <= 100; ++k)
        {
            sample(SPIN, LEVEL_UP);
            if (k % COMPASS_EVERY == 0)
            {
                field(LEVEL_FIELD);
            }
            turn();
        }
        // A field refused by the one that flies is given to the other too.
        field({});
        still(1);
        imuIs(ImuState::LOST);
        turn();
        measuring();
        still(5);

        EXPECT_EQ(observed.starts, 2);
        EXPECT_EQ(observed.starts, m_filter.starts);
        ASSERT_GT(observed.samples.size(), 100U);
        expectSameSamples(observed.samples, m_filter.samples);
        ASSERT_GT(observed.fields.size(), 1U);
        ASSERT_EQ(observed.fields.size(), m_filter.fields.size());
        for (std::size_t i = 0; i < observed.fields.size(); ++i)
        {
            expectSameVector(observed.fields[i], m_filter.fields[i]);
        }
    }

    TEST_F(AttitudeManagerObservingTest, PublishesTheObservedAngles)
    {
        ready();
        // The two filters calculate the same: one step more sets them apart.
        observed.step({.angularRate = {.x = 0.5F, .y = 0.0F, .z = 0.0F},
                       .acceleration = {},
                       .span = 1.0F,
                       .thrusts = {}});
        const std::size_t before = m_telemetry.samplesOf(OBSERVED.path).size();

        still(1);

        ASSERT_EQ(m_telemetry.samplesOf(OBSERVED.path).size(), before + 1);
        AttitudeData expected = last();
        expected.orientation = observed.orientation();
        expectAngles(lastPublished(OBSERVED), expected);
        expectAngles(lastPublished(ANGLES), last());
        EXPECT_GT(lastPublished(OBSERVED).values.at(0), lastPublished(ANGLES).values.at(0) + 20.0F);
    }

    TEST_F(AttitudeManagerObservingTest, ALossForgetsTheObservedAngles)
    {
        ready();
        const std::size_t before = m_telemetry.samplesOf(OBSERVED.path).size();

        imuIs(ImuState::LOST);
        turn();
        imuIs(ImuState::MEASURING);
        turn();
        sample({}, LEVEL_UP);
        turn();

        EXPECT_EQ(m_telemetry.samplesOf(OBSERVED.path).size(), before);
    }

    TEST(AttitudeManagerObservedTest, ABrokenObservedFilterChangesNothing)
    {
        constexpr std::uint32_t SAMPLES = 100;
        BrokenAttitudeFilter broken;
        DroneApart alone(nullptr);
        DroneApart observing(&broken);

        alone.fly(SAMPLES);
        observing.fly(SAMPLES);

        ASSERT_GT(alone.told().size(), std::size_t{SAMPLES});
        ASSERT_EQ(observing.told().size(), alone.told().size());
        for (std::size_t i = 0; i < alone.told().size(); ++i)
        {
            SCOPED_TRACE(i);
            expectSameAttitude(observing.told()[i], alone.told()[i]);
        }
        EXPECT_EQ(observing.sent(), alone.sent());
        EXPECT_EQ(observing.observedSamples(), 0U);
        EXPECT_EQ(observing.warnings(), 1U);
        EXPECT_EQ(alone.warnings(), 0U);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::attitude
