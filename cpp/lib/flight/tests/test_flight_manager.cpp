#include "attitude/constants/control_settings.hpp"
#include "attitude/models/attitude_data.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "attitude/services/attitude_estimator.hpp"
#include "attitude/services/attitude_manager.hpp"
#include "attitude/services/complementary_filter.hpp"
#include "attitude/services/null_attitude_listener.hpp"
#include "attitude/types/attitude_event.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "capture_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/services/esc_manager.hpp"
#include "fake_esc_backend.hpp"
#include "flight/constants/stick_rates.hpp"
#include "flight/models/flight_data.hpp"
#include "flight/services/flight_manager.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_state.hpp"
#include "flight/utilities/setpoint_of.hpp"
#include "imu/models/vector3.hpp"
#include "imu/types/imu_state.hpp"
#include "made_up_imu.hpp"
#include "motor/services/motor_manager.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/types/rc_state.hpp"
#include "rc/utilities/rc_scaling.hpp"
#include "recording_flight_listener.hpp"
#include "recording_telemetry.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"

#include <gtest/gtest.h>

#include <act_ao/manual_active_object.hpp>
#include <act_foundation/logger/logs_level.hpp>
#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <stop_token>
#include <string_view>
#include <thread>
#include <vector>

namespace quadrille::flight
{
namespace
{

    using attitude::AttitudeState;
    using imu::ImuState;
    using rc::RcState;

    /** @brief The four motors stopped */
    constexpr esc::EscCommands STOPS{0.0F, 0.0F, 0.0F, 0.0F};

    /** @brief The four motors at the idle, on the curve of the tests */
    constexpr esc::EscCommands IDLE{
        attitude::IDLE_THRUST, attitude::IDLE_THRUST, attitude::IDLE_THRUST, attitude::IDLE_THRUST};

    /** @brief The sticks at rest, the throttle down, and the arm switch off, then on */
    constexpr rc::RcCommands OFF{.armed = false};
    constexpr rc::RcCommands ON{.armed = true};

    /** @brief The same, the mode switch on angle */
    constexpr rc::RcCommands ANGLE_OFF{.armed = false, .angle = true};
    constexpr rc::RcCommands ANGLE_ON{.armed = true, .angle = true};

    /** @brief The time between two frames of the radio */
    constexpr act::os::Clock::duration FRAME_PERIOD{std::chrono::milliseconds{7}};

    /** @brief The frames of a second */
    constexpr int SECOND_OF_FRAMES = 143;

    /** @brief How far a command may be from the one expected: the offset learnt is nearly zero */
    constexpr float NEAR = 0.001F;

    /** @brief The group of flight, and its natural rate, in Hz */
    constexpr std::string_view STATE = "flight.state";
    constexpr std::uint16_t STATE_HZ = 143;

    /** @brief The groups of attitude: what it was asked in angle, and the rates it asked for */
    constexpr std::string_view WANTED = "attitude.wanted.angles";
    constexpr std::string_view RATES = "attitude.setpoint";

    /** @brief What the listener is told of a drone that may arm, and of one that is armed */
    constexpr FlightData READY{.state = FlightState::READY, .missing = {}};
    constexpr FlightData ARMED{.state = FlightState::ARMED, .missing = {}};

    /** @brief What the listener is told of a drone that may not arm, a condition missing */
    constexpr FlightData without(ArmingCondition condition)
    {
        return {.state = FlightState::NOT_READY, .missing = condition};
    }

    /** @brief The arm switch on, and a throttle */
    constexpr rc::RcCommands onAt(float throttle)
    {
        return {.throttle = throttle, .armed = true};
    }

    /** @brief Whether each command is near the one expected */
    bool areNear(const esc::EscCommands &commands, const esc::EscCommands &expected)
    {
        for (std::size_t i = 0; i < expected.size(); ++i)
        {
            if (std::abs(commands.at(i) - expected.at(i)) > NEAR)
            {
                return false;
            }
        }
        return true;
    }

    /** @brief Check a channel that is 1 or 0 */
    void expectSwitch(const telemetry::ChannelSpec &channel, const char *name)
    {
        EXPECT_STREQ(channel.name, name);
        EXPECT_STREQ(channel.unit, "");
        EXPECT_FLOAT_EQ(channel.scale, 1.0F);
        EXPECT_FLOAT_EQ(channel.offset, 0.0F);
    }

    /** @brief flight over the true attitude and motor: the test plays rc, imu and the ESC */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class FlightManagerTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            startTheRest();
            ASSERT_TRUE(m_flight.init());
        }

        /** @brief Start what flight is given */
        void startTheRest()
        {
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_esc.init());
            ASSERT_TRUE(m_motor.init());
            ASSERT_TRUE(m_attitude.init());
            m_events.start(m_attitude);
        }

        /** @brief imu tells a new state, and the loop makes its turn */
        void imuIs(ImuState state)
        {
            m_attitude.onImuData(m_imu.change(state));
            m_events.runUntilIdle();
        }

        /** @brief Samples of the IMU, a millisecond and a turn of the loop each */
        void samples(std::uint32_t count,
                     const imu::Vector3 &rate,
                     const imu::Vector3 &acceleration)
        {
            for (std::uint32_t k = 0; k < count; ++k)
            {
                m_attitude.onImuData(m_imu.sample(rate, acceleration));
                m_events.runUntilIdle();
            }
        }

        /** @brief Samples of a still and level drone */
        void still(std::uint32_t count)
        {
            samples(count, {}, attitude::LEVEL_UP);
        }

        /** @brief The IMU starts again on a still drone, its right side down by an angle: READY */
        void readyAt(float degrees)
        {
            const float angle = degrees * std::numbers::pi_v<float> / 180.0F;
            const float gravity = attitude::LEVEL_UP.z;
            imuIs(ImuState::STARTING);
            imuIs(ImuState::MEASURING);
            samples(attitude::AttitudeEstimator::START_SAMPLES,
                    {},
                    {.x = 0.0F, .y = gravity * std::sin(angle), .z = gravity * std::cos(angle)});
            ASSERT_EQ(m_attitude.lastAttitude().state, AttitudeState::READY);
        }

        /** @brief How far the drone leans, as attitude tells it, in degrees; it must be READY */
        [[nodiscard]] float tilt() const
        {
            const attitude::AttitudeData data = m_attitude.lastAttitude();
            EXPECT_TRUE(data.orientation.has_value());
            return attitude::tiltOf(data.orientation.value_or(attitude::Quaternion{}));
        }

        /** @brief rc tells a change of the state of the link */
        void linkIs(RcState state)
        {
            m_time += FRAME_PERIOD;
            m_flight.onRcSwitches({.state = state, .time = m_time, .switches = {}});
        }

        /** @brief rc tells a frame: its sticks, then its switches */
        void frame(const rc::RcCommands &commands)
        {
            m_time += FRAME_PERIOD;
            m_flight.onRcSticks(
                {.time = m_time, .sticks = rc::scaling::sticksOf(commands), .channels = {}});
            m_flight.onRcSwitches({.state = RcState::RECEIVING,
                                   .time = m_time,
                                   .switches = rc::scaling::switchesOf(commands)});
        }

        /** @brief The fresh gesture: a frame with the switch off, then one with it on */
        void gesture(float throttle = 0.0F)
        {
            frame(OFF);
            frame(onAt(throttle));
        }

        /** @brief Armed, on a drone still and level */
        void armed()
        {
            readyAt(0.0F);
            linkIs(RcState::RECEIVING);
            gesture();
            ASSERT_FALSE(m_motor.isCut());
            m_sink.lines.clear();
        }

        /** @brief The switch stays on for a second, the throttle down: check that the motors stay
         *         cut, with no log */
        void expectStaysCut()
        {
            m_sink.lines.clear();
            for (int k = 0; k < SECOND_OF_FRAMES; ++k)
            {
                frame(ON);
                ASSERT_TRUE(m_motor.isCut()) << "frame " << k;
            }
            EXPECT_EQ(linesOfFlight(), 0U);
        }

        /** @brief Check that the fresh gesture arms, with one log */
        void expectArmsOnAGesture()
        {
            m_sink.lines.clear();
            gesture();
            EXPECT_FALSE(m_motor.isCut());
            EXPECT_EQ(m_sink.linesWith({"INFO", " flight: armed"}), 1U);
            EXPECT_EQ(linesOfFlight(), 1U);
        }

        /** @brief Check that the gesture is refused, with one log that says why */
        void expectRefused(float throttle, std::string_view reason)
        {
            SCOPED_TRACE(reason);
            m_sink.lines.clear();
            gesture(throttle);
            EXPECT_TRUE(m_motor.isCut());
            EXPECT_EQ(m_sink.linesWith({"WARN", " flight: not armed: ", reason}), 1U);
            EXPECT_EQ(linesOfFlight(), 1U);
        }

        /** @brief Check that the motors are cut, with one log that says why */
        void expectDisarmed(std::string_view reason)
        {
            EXPECT_TRUE(m_motor.isCut());
            EXPECT_EQ(m_sink.linesWith({"INFO", " flight: disarmed: ", reason}), 1U);
            EXPECT_EQ(linesOfFlight(), 1U);
        }

        /** @brief Check how many samples flight.state has, and that the last one is of the last
         * call of rc: its time, whether the drone is armed, and whether in angle */
        void expectPublished(std::size_t count, float armed, float angle = 0.0F)
        {
            const std::vector<telemetry::PublishedSample> published = m_telemetry.samplesOf(STATE);
            ASSERT_EQ(published.size(), count);
            EXPECT_EQ(published.back().time, m_time);
            EXPECT_EQ(published.back().values, (std::vector<float>{armed, angle}));
        }

        /** @brief Ready to arm, the link up, the telemetry on */
        void readyToArm()
        {
            readyAt(0.0F);
            linkIs(RcState::RECEIVING);
            m_sink.lines.clear();
            m_telemetry.turnOn();
        }

        /** @brief Check that the drone has just armed, in a mode, with one log */
        void expectArmedIn(std::string_view mode)
        {
            EXPECT_FALSE(m_motor.isCut());
            EXPECT_EQ(m_sink.linesWith({"INFO", " flight: armed in ", mode}), 1U);
            EXPECT_EQ(linesOfFlight(), 1U);
            m_sink.lines.clear();
        }

        /** @return The values that a group published last, for the next sample of a still drone;
         *          none if it published nothing for it */
        [[nodiscard]] std::vector<float> publishedNext(std::string_view group)
        {
            const std::size_t before = m_telemetry.samplesOf(group).size();
            still(1);
            const std::vector<telemetry::PublishedSample> after = m_telemetry.samplesOf(group);
            return after.size() == before ? std::vector<float>{} : after.back().values;
        }

        /** @return What the listener was told last */
        [[nodiscard]] FlightData toldLast() const
        {
            return m_listenerOfFlight.told.empty() ? FlightData{} : m_listenerOfFlight.told.back();
        }

        /** @brief The switch stays on for a second, all else ready: check that the listener is told
         *         that the switch must go off, then that the drone is ready once it is */
        void expectTheSwitchIsMissing()
        {
            for (int k = 0; k < SECOND_OF_FRAMES; ++k)
            {
                frame(ON);
                ASSERT_EQ(toldLast(), without(ArmingCondition::ARM_SWITCH)) << "frame " << k;
            }
            frame(OFF);
            EXPECT_EQ(toldLast(), READY);
        }

        /** @brief The gesture at a throttle, then the switch off: check that it arms if and only if
         *         the listener was told ready just before
         *  @return Whether it armed */
        bool armsOnlyIfToldReady(float throttle)
        {
            frame({.throttle = throttle, .armed = false});
            const bool wasReady = toldLast() == READY;
            frame(onAt(throttle));
            const bool hasArmed = !m_motor.isCut();
            EXPECT_EQ(wasReady, hasArmed);
            EXPECT_EQ(toldLast() == ARMED, hasArmed);
            frame(OFF);
            return hasArmed;
        }

        /** @brief The lines of flight, at every level */
        [[nodiscard]] std::size_t linesOfFlight() const
        {
            return m_sink.linesWith({" flight: "});
        }

        /** @return What the ESC is sent for the next sample of a still drone */
        [[nodiscard]] esc::EscCommands sentNext()
        {
            m_backend.sent.clear();
            still(1);
            EXPECT_EQ(m_backend.sent.size(), 1U);
            return m_backend.sent.empty() ? esc::EscCommands{} : m_backend.sent.back();
        }

        act::timer::ManualTimerManager m_clock; ///< Never moved: no timer fires
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{{.system = m_clock, .logical = m_clock}, m_sink};
        telemetry::RecordingTelemetry m_telemetry{m_diag};
        esc::FakeEscBackend m_backend;
        esc::EscManager m_esc{m_diag, m_backend};
        /** @brief On the curve 0, a command is a thrust */
        motor::MotorManager m_motor{m_diag, m_esc, {.curve = 0.0F}};
        act::ao::ManualActiveObject<attitude::AttitudeEvent> m_events{
            attitude::AttitudeManager::QUEUE_CAPACITY};
        attitude::ComplementaryFilter m_filter;
        attitude::NullAttitudeListener m_listener;
        attitude::AttitudeManager m_attitude{{.system = m_clock, .logical = m_clock},
                                             m_diag,
                                             m_telemetry.root(),
                                             m_motor,
                                             m_filter,
                                             m_events,
                                             m_listener};
        RecordingFlightListener m_listenerOfFlight;
        FlightManager m_flight{m_diag, m_telemetry.root(), m_attitude, m_motor, m_listenerOfFlight};
        attitude::MadeUpImu m_imu;
        /** @brief The time of the last data of rc; far from zero, as the logical clock may be */
        act::os::Clock::time_point m_time{std::chrono::hours{3}};
    };

    /** @brief The same, but init() of flight is left to the test */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class FlightManagerNotStartedTest : public FlightManagerTest
    {
      protected:
        void SetUp() override
        {
            startTheRest();
        }
    };

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the sticks,
    // the angles and the counts are the cases themselves, each read where it is used

    TEST_F(FlightManagerTest, ArmsOnAFreshGesture)
    {
        readyAt(0.0F);
        linkIs(RcState::RECEIVING);
        m_sink.lines.clear();

        frame(OFF);
        EXPECT_TRUE(m_motor.isCut());
        frame(ON);

        EXPECT_FALSE(m_motor.isCut());
        EXPECT_EQ(m_sink.linesWith({"INFO", " flight: armed"}), 1U);
        // Neither the first frame nor the next ones say more.
        frame(ON);
        EXPECT_FALSE(m_motor.isCut());
        EXPECT_EQ(linesOfFlight(), 1U);
    }

    TEST_F(FlightManagerTest, ASwitchOnFromTheStart)
    {
        readyAt(0.0F);
        linkIs(RcState::RECEIVING);

        expectStaysCut();
        expectArmsOnAGesture();
    }

    TEST_F(FlightManagerTest, RefusesWithItsReason)
    {
        linkIs(RcState::RECEIVING);
        // Before imu tells anything, then while it starts. The first condition missing is told.
        expectRefused(0.0F, "the attitude is starting");
        imuIs(ImuState::STARTING);
        expectRefused(0.5F, "the attitude is starting");
        imuIs(ImuState::LOST);
        expectRefused(0.0F, "the attitude is lost");

        readyAt(0.0F);
        expectRefused(0.05F, "the throttle is not low");
        expectRefused(0.5F, "the throttle is not low");
        expectRefused(std::numeric_limits<float>::quiet_NaN(), "the throttle is not low");

        // On the limit itself: attitude does not round it to under it.
        readyAt(25.0F);
        ASSERT_GE(tilt(), 25.0F);
        expectRefused(0.0F, "the tilt is 25.000 degrees, not under 25.000");
        expectRefused(0.5F, "the throttle is not low");
        readyAt(90.0F);
        expectRefused(0.0F, "the tilt is 90.000 degrees");
        readyAt(180.0F);
        expectRefused(0.0F, "the tilt is 180.000 degrees");
    }

    TEST_F(FlightManagerTest, ArmsJustUnderTheLimits)
    {
        readyAt(24.0F);
        linkIs(RcState::RECEIVING);

        gesture(0.049F);

        EXPECT_FALSE(m_motor.isCut());
    }

    TEST_F(FlightManagerTest, ARefusalNeedsANewGesture)
    {
        readyAt(0.0F);
        linkIs(RcState::RECEIVING);
        expectRefused(0.5F, "the throttle");
        // The throttle is down now, and the switch is still on.
        expectStaysCut();
        expectArmsOnAGesture();
        frame(OFF);

        // The same with the attitude, then the tilt.
        imuIs(ImuState::LOST);
        expectRefused(0.0F, "the attitude");
        readyAt(90.0F);
        expectStaysCut();
        expectRefused(0.0F, "the tilt");
        readyAt(0.0F);
        expectStaysCut();
        expectArmsOnAGesture();
    }

    TEST_F(FlightManagerTest, CutsOnTheSwitch)
    {
        armed();

        frame(OFF);

        expectDisarmed("the arm switch is off");
        // Neither the next frames nor a loss of the radio say more.
        frame(OFF);
        frame(OFF);
        linkIs(RcState::LOST);
        EXPECT_TRUE(m_motor.isCut());
        EXPECT_EQ(linesOfFlight(), 1U);
        linkIs(RcState::RECEIVING);
        expectArmsOnAGesture();
    }

    TEST_F(FlightManagerTest, CutsOnTheLossOfTheRadio)
    {
        armed();

        linkIs(RcState::LOST);

        expectDisarmed("the radio is lost");
        linkIs(RcState::RECEIVING);
        expectStaysCut();
        expectArmsOnAGesture();
    }

    TEST_F(FlightManagerTest, CutsOnARadioThatStarts)
    {
        armed();

        linkIs(RcState::STARTING);

        expectDisarmed("the radio is starting");
    }

    TEST_F(FlightManagerTest, ASwitchOffBeforeAChangeOfTheLinkIsForgotten)
    {
        readyAt(0.0F);
        for (const RcState state : {RcState::STARTING, RcState::RECEIVING, RcState::LOST})
        {
            SCOPED_TRACE(rc::rcStateName(state));
            linkIs(RcState::RECEIVING);
            frame(OFF);
            linkIs(state);
            expectStaysCut();
        }
        expectArmsOnAGesture();
    }

    TEST_F(FlightManagerTest, CutsOnTheLossOfTheAttitude)
    {
        armed();

        imuIs(ImuState::LOST);
        frame(ON);

        expectDisarmed("the attitude is lost");
        // The IMU is back.
        readyAt(0.0F);
        expectStaysCut();
        expectArmsOnAGesture();
    }

    TEST_F(FlightManagerTest, CutsOnAnAttitudeThatStarts)
    {
        // Lost, then back, between two frames.
        armed();

        imuIs(ImuState::LOST);
        imuIs(ImuState::MEASURING);
        ASSERT_EQ(m_attitude.lastAttitude().state, AttitudeState::STARTING);
        frame(ON);

        expectDisarmed("the attitude is starting");
    }

    TEST_F(FlightManagerTest, CutsAfterASilenceOfTheCommands)
    {
        armed();
        m_telemetry.turnOn();

        ++m_backend.silenceCount;
        EXPECT_EQ(sentNext(), STOPS);
        frame(ON);

        expectDisarmed("motor is cut by something else");
        expectPublished(1, 0.0F);
        expectStaysCut();
        expectArmsOnAGesture();
        EXPECT_TRUE(areNear(sentNext(), IDLE));
    }

    TEST_F(FlightManagerTest, TheSwitchIsToldBeforeTheMotors)
    {
        armed();

        m_motor.cut();
        frame(OFF);

        expectDisarmed("the arm switch is off");
    }

    TEST_F(FlightManagerTest, ArmsWithTheSticksOfThatFrame)
    {
        armed();
        frame(onAt(0.8F));
        EXPECT_TRUE(areNear(sentNext(), {0.8F, 0.8F, 0.8F, 0.8F}));
        frame(OFF);
        EXPECT_EQ(sentNext(), STOPS);

        // The frame that cut is the first one of the gesture.
        frame(ON);

        EXPECT_TRUE(areNear(sentNext(), IDLE));
    }

    TEST_F(FlightManagerTest, GivesTheSetpointBeforeItReleases)
    {
        // The loop turns without a pause in its thread, and the frames come in this one. A release
        // made before the setpoint of its frame shows in some of the flights: the first thrusts
        // are those of the flight before.
        constexpr int FLIGHTS = 20'000;
        // The sink of the tests takes the lines of one thread only.
        m_diag.rootLogger().setLevel(act::foundation::LogsLevel::NONE);
        readyAt(0.0F);
        linkIs(RcState::RECEIVING);
        m_backend.sent.clear();
        std::atomic<std::uint32_t> turns{0};
        std::jthread loop([&](const std::stop_token &stop) {
            while (!stop.stop_requested())
            {
                still(1);
                turns.fetch_add(1);
                // On one core, the frames would wait for the end of its time slice.
                std::this_thread::yield();
            }
        });
        const auto waitForAWholeTurn = [&] {
            // The turn that runs may have begun before: the next one has not.
            const std::uint32_t before = turns.load();
            while (turns.load() - before < 2)
            {
                std::this_thread::yield();
            }
        };

        for (int k = 0; k < FLIGHTS; ++k)
        {
            frame(OFF);
            waitForAWholeTurn();
            frame(ON);
            waitForAWholeTurn();
            frame(onAt(0.8F));
            waitForAWholeTurn();
        }
        loop.request_stop();
        loop.join();

        int releases = 0;
        int notIdle = 0;
        bool wasStopped = true;
        for (const esc::EscCommands &commands : m_backend.sent)
        {
            const bool isStopped = commands == STOPS;
            if (wasStopped && !isStopped)
            {
                ++releases;
                notIdle += areNear(commands, IDLE) ? 0 : 1;
            }
            wasStopped = isStopped;
        }
        EXPECT_EQ(releases, FLIGHTS);
        EXPECT_EQ(notIdle, 0);
    }

    TEST_F(FlightManagerTest, GivesTheSticksOfEachFrame)
    {
        constexpr rc::RcCommands STICKS{.roll = 0.1F,
                                        .pitch = -0.2F,
                                        .yaw = 0.3F,
                                        .throttle = 0.4F,
                                        .armed = true};
        constexpr float RATE_SCALE = 0.0011F;
        armed();
        m_telemetry.turnOn();

        frame(STICKS);
        still(1);

        const std::vector<telemetry::PublishedSample> taken =
            m_telemetry.samplesOf("attitude.setpoint");
        ASSERT_EQ(taken.size(), 1U);
        const attitude::RateSetpoint expected = setpointOf(rc::scaling::sticksOf(STICKS));
        EXPECT_NEAR(taken.back().values.at(0), expected.rate.x, RATE_SCALE);
        EXPECT_NEAR(taken.back().values.at(1), expected.rate.y, RATE_SCALE);
        EXPECT_NEAR(taken.back().values.at(2), expected.rate.z, RATE_SCALE);
        EXPECT_NEAR(taken.back().values.at(3), expected.throttle, NEAR);
    }

    TEST_F(FlightManagerTest, ArmsInTheModeOfTheSwitch)
    {
        readyToArm();
        const std::size_t before = m_telemetry.samplesOf(STATE).size();

        frame(OFF);
        frame(ON);
        expectArmedIn("acro");
        expectPublished(before + 2, 1.0F, 0.0F);

        frame(ANGLE_OFF);
        m_sink.lines.clear();
        frame(ANGLE_ON);
        expectArmedIn("angle");
        expectPublished(before + 4, 1.0F, 1.0F);
    }

    TEST_F(FlightManagerTest, TheFrameThatArmsSaysTheMode)
    {
        // The mode switch moves between the two frames of the gesture.
        readyToArm();

        frame(ANGLE_OFF);
        frame(ON);
        expectArmedIn("acro");

        frame(OFF);
        m_sink.lines.clear();
        frame(ANGLE_ON);
        expectArmedIn("angle");
    }

    TEST_F(FlightManagerTest, AngleStaysInFlight)
    {
        readyToArm();
        frame(ANGLE_OFF);
        frame(ANGLE_ON);

        frame({.roll = 0.5F, .armed = true, .angle = false});

        const std::vector<float> wanted = publishedNext(WANTED);
        ASSERT_EQ(wanted.size(), 2U);
        EXPECT_NEAR(wanted.at(0), 27.5F, 0.01F);
        EXPECT_NEAR(wanted.at(1), 0.0F, 0.01F);
        expectPublished(m_telemetry.samplesOf(STATE).size(), 1.0F, 1.0F);
    }

    TEST_F(FlightManagerTest, AcroStaysInFlight)
    {
        readyToArm();
        frame(OFF);
        frame(ON);

        frame({.roll = 0.5F, .armed = true, .angle = true});

        const std::vector<float> rates = publishedNext(RATES);
        ASSERT_EQ(rates.size(), 4U);
        EXPECT_NEAR(rates.at(0), rateOf(0.5F, ROLL_RATES), 0.0011F);
        EXPECT_TRUE(m_telemetry.samplesOf(WANTED).empty());
        expectPublished(m_telemetry.samplesOf(STATE).size(), 1.0F, 0.0F);
    }

    TEST_F(FlightManagerTest, ShowsTheModeOfTheSwitchWhileDisarmed)
    {
        readyToArm();
        const std::size_t before = m_telemetry.samplesOf(STATE).size();

        frame(ANGLE_OFF);
        expectPublished(before + 1, 0.0F, 1.0F);
        frame(OFF);
        expectPublished(before + 2, 0.0F, 0.0F);
    }

    TEST_F(FlightManagerTest, ALossInAngleThenAnotherMode)
    {
        readyToArm();
        frame(ANGLE_OFF);
        frame(ANGLE_ON);
        m_sink.lines.clear();

        linkIs(RcState::LOST);
        expectDisarmed("the radio is lost");
        expectPublished(m_telemetry.samplesOf(STATE).size(), 0.0F, 1.0F);

        linkIs(RcState::RECEIVING);
        frame(OFF);
        m_sink.lines.clear();
        frame(ON);
        expectArmedIn("acro");
    }

    TEST_F(FlightManagerTest, FliesUpsideDown)
    {
        // Half a turn in 200 ms, in free fall: the acceleration says nothing of where up is.
        constexpr std::uint32_t TURN_MS = 200;
        constexpr std::uint32_t SAMPLES_OF_A_FRAME = 8;
        constexpr float RATE = std::numbers::pi_v<float> * 1000.0F / static_cast<float>(TURN_MS);
        armed();

        for (std::uint32_t k = 0; k < TURN_MS; k += SAMPLES_OF_A_FRAME)
        {
            samples(SAMPLES_OF_A_FRAME, {.x = RATE, .y = 0.0F, .z = 0.0F}, {});
            frame(onAt(0.5F));
            ASSERT_FALSE(m_motor.isCut()) << "at " << tilt() << " degrees";
        }

        EXPECT_GT(tilt(), 179.0F);
        // Nor does the throttle cut, whatever it is.
        for (const float throttle : {0.0F, 0.5F, 1.0F})
        {
            frame(onAt(throttle));
            EXPECT_FALSE(m_motor.isCut()) << "throttle " << throttle;
        }
        EXPECT_EQ(linesOfFlight(), 0U);
    }

    TEST_F(FlightManagerTest, KeepsTheMotorsCutWhileDisarmed)
    {
        readyAt(0.0F);
        linkIs(RcState::RECEIVING);

        // A release that flight did not make holds until its next call at most: the switch on from
        // the start, off, a gesture refused, a loss.
        m_motor.release();
        frame(ON);
        EXPECT_TRUE(m_motor.isCut());
        m_motor.release();
        frame(OFF);
        EXPECT_TRUE(m_motor.isCut());
        m_motor.release();
        frame(onAt(0.5F));
        EXPECT_TRUE(m_motor.isCut());
        m_motor.release();
        linkIs(RcState::LOST);
        EXPECT_TRUE(m_motor.isCut());
    }

    TEST_F(FlightManagerTest, MakesItsGroup)
    {
        const telemetry::TelemetryGroup *group = m_telemetry.group(STATE);
        ASSERT_NE(group, nullptr);
        EXPECT_EQ(group->naturalHz(), STATE_HZ);
        ASSERT_EQ(group->channels().size(), 2U);
        expectSwitch(group->channels()[0], "armed");
        expectSwitch(group->channels()[1], "angle");
    }

    TEST_F(FlightManagerTest, PublishesTheState)
    {
        m_telemetry.turnOn();
        readyAt(0.0F);

        linkIs(RcState::RECEIVING);
        expectPublished(1, 0.0F);
        frame(OFF);
        expectPublished(2, 0.0F);
        frame(ON);
        expectPublished(3, 1.0F);
        frame(ON);
        expectPublished(4, 1.0F);
        frame(OFF);
        expectPublished(5, 0.0F);
    }

    TEST_F(FlightManagerTest, PublishesTheCutOfALossOfTheRadio)
    {
        armed();
        m_telemetry.turnOn();

        frame(ON);
        expectPublished(1, 1.0F);
        linkIs(RcState::LOST);

        // No frame comes to tell it.
        expectPublished(2, 0.0F);
    }

    TEST_F(FlightManagerTest, PublishesTheStateAsItIsAtAChangeOfTheLink)
    {
        armed();
        m_telemetry.turnOn();

        // rc never tells it while the drone is armed: it cuts nothing.
        linkIs(RcState::RECEIVING);
        expectPublished(1, 1.0F);
        linkIs(RcState::STARTING);
        expectPublished(2, 0.0F);
        linkIs(RcState::RECEIVING);
        expectPublished(3, 0.0F);
    }

    TEST_F(FlightManagerNotStartedTest, NothingArmsBeforeInit)
    {
        readyAt(0.0F);
        linkIs(RcState::RECEIVING);
        gesture();
        EXPECT_TRUE(m_motor.isCut());
        frame(OFF);

        // A switch seen off before does not count either.
        ASSERT_TRUE(m_flight.init());
        expectStaysCut();
        expectArmsOnAGesture();
    }

    TEST_F(FlightManagerNotStartedTest, InitCutsTheMotors)
    {
        m_motor.release();

        ASSERT_TRUE(m_flight.init());

        EXPECT_TRUE(m_motor.isCut());
    }

    TEST_F(FlightManagerNotStartedTest, InitTellsThatTheRadioIsMissing)
    {
        EXPECT_TRUE(m_listenerOfFlight.told.empty());

        ASSERT_TRUE(m_flight.init());

        EXPECT_EQ(m_listenerOfFlight.told, (std::vector{without(ArmingCondition::RADIO)}));
    }

    TEST_F(FlightManagerTest, TellsEachChangeOnce)
    {
        linkIs(RcState::RECEIVING);
        for (int k = 0; k < SECOND_OF_FRAMES; ++k)
        {
            frame(OFF);
        }
        readyAt(0.0F);
        frame(OFF);
        frame(OFF);
        frame(ON);
        frame(ON);
        frame(OFF);
        linkIs(RcState::LOST);

        EXPECT_EQ(m_listenerOfFlight.told,
                  (std::vector{without(ArmingCondition::RADIO),
                               without(ArmingCondition::ATTITUDE),
                               READY,
                               ARMED,
                               READY,
                               without(ArmingCondition::RADIO)}));
    }

    TEST_F(FlightManagerTest, TellsTheFirstConditionMissing)
    {
        readyAt(90.0F);
        linkIs(RcState::RECEIVING);

        frame(OFF);
        EXPECT_EQ(toldLast(), without(ArmingCondition::TILT));
        frame({.throttle = 0.5F, .armed = false});
        EXPECT_EQ(toldLast(), without(ArmingCondition::THROTTLE));
        frame(onAt(0.5F));
        EXPECT_EQ(toldLast(), without(ArmingCondition::ARM_SWITCH));
        imuIs(ImuState::LOST);
        frame(onAt(0.5F));
        EXPECT_EQ(toldLast(), without(ArmingCondition::ATTITUDE));
        linkIs(RcState::LOST);
        EXPECT_EQ(toldLast(), without(ArmingCondition::RADIO));
    }

    TEST_F(FlightManagerTest, ASwitchLeftOnIsNotReady)
    {
        readyAt(0.0F);
        linkIs(RcState::RECEIVING);
        {
            SCOPED_TRACE("from the start");
            expectTheSwitchIsMissing();
        }
        {
            SCOPED_TRACE("after a refusal, the throttle down since");
            gesture(0.5F);
            expectTheSwitchIsMissing();
        }
        {
            SCOPED_TRACE("after a loss of the radio");
            gesture();
            ASSERT_EQ(toldLast(), ARMED);
            linkIs(RcState::LOST);
            EXPECT_EQ(toldLast(), without(ArmingCondition::RADIO));
            linkIs(RcState::RECEIVING);
            expectTheSwitchIsMissing();
        }
        {
            SCOPED_TRACE("after a cut made elsewhere");
            gesture();
            ASSERT_EQ(toldLast(), ARMED);
            m_motor.cut();
            expectTheSwitchIsMissing();
        }
    }

    TEST_F(FlightManagerTest, ReadyIsWhatArms)
    {
        linkIs(RcState::RECEIVING);
        int armings = 0;
        for (const float degrees : {0.0F, 24.0F, 25.0F, 90.0F})
        {
            readyAt(degrees);
            for (const float throttle :
                 {0.0F, 0.049F, 0.05F, 0.5F, std::numeric_limits<float>::quiet_NaN()})
            {
                SCOPED_TRACE(testing::Message() << degrees << " degrees, throttle " << throttle);
                armings += armsOnlyIfToldReady(throttle) ? 1 : 0;
            }
        }
        // 0 and 24 degrees, each at 0 and 0.049.
        EXPECT_EQ(armings, 4);
    }

    TEST_F(FlightManagerTest, TellsOnceTheMotorsAreCutOrReleased)
    {
        readyAt(0.0F);
        linkIs(RcState::RECEIVING);
        m_listenerOfFlight.whenTold = [this](const FlightData &data) {
            EXPECT_EQ(m_motor.isCut(), data.state != FlightState::ARMED);
        };

        gesture();
        frame(OFF);
        gesture();
        linkIs(RcState::LOST);

        EXPECT_EQ(m_listenerOfFlight.told,
                  (std::vector{without(ArmingCondition::RADIO),
                               READY,
                               ARMED,
                               READY,
                               ARMED,
                               without(ArmingCondition::RADIO)}));
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::flight
