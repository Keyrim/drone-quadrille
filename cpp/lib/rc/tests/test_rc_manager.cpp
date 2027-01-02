#include "capture_log_sink.hpp"
#include "fake_rc_backend.hpp"
#include "rc_data.hpp"
#include "recording_rc_listener.hpp"
#include "recording_telemetry.hpp"
#include "silent_telemetry.hpp"

#include "diag/services/diag_manager.hpp"
#include "rc/constants/rc_constants.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/models/rc_sticks.hpp"
#include "rc/models/rc_sticks_data.hpp"
#include "rc/models/rc_switches_data.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "rc/services/rc_manager.hpp"
#include "rc/types/rc_event.hpp"
#include "rc/types/rc_state.hpp"
#include "rc/utilities/rc_scaling.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/manual_active_object.hpp>
#include <act_foundation/pointer_callback.hpp>
#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
#include <variant>
#include <vector>

namespace quadrille::rc
{
namespace
{

    using std::chrono::milliseconds;

    /** @brief An action that a timer manager runs once, at one of its hooks */
    using Action = act::foundation::PointerCallback<>;

    /** @brief The loss timeout of the spec: pinned here, not read from the constant */
    constexpr milliseconds LOSS{200};
    constexpr milliseconds JUST_BEFORE_LOSS{199};
    constexpr milliseconds ONE_MS{1};
    constexpr milliseconds SILENCE{10000};
    constexpr milliseconds FRAME_PERIOD{7};
    constexpr int FRAMES_IN_A_SECOND = 142;
    constexpr milliseconds BEFORE_DROPS{50};
    constexpr milliseconds AFTER_DROPS{150};

    /** @brief Some channels, none at the ends, so that the commands tell them apart */
    constexpr RcChannels CHANNELS{
        1500, 1250, 1750, 1500, 2000, 2000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000};

    /** @brief One call of a listener: which one, and what it was told */
    struct JournalEntry
    {
        const AbsRcListener *listener;                   ///< The one called
        std::variant<RcSticksData, RcSwitchesData> told; ///< What the call gave
    };

    /** @brief A listener that writes what it is told, with itself, to a journal shared by several
     */
    class JournalListener final : public AbsRcListener
    {
      public:
        explicit JournalListener(std::vector<JournalEntry> &journal)
            : m_journal(journal)
        {
        }

        void onRcSticks(const RcSticksData &data) override
        {
            m_journal.push_back({.listener = this, .told = data});
        }

        void onRcSwitches(const RcSwitchesData &data) override
        {
            m_journal.push_back({.listener = this, .told = data});
        }

      private:
        std::vector<JournalEntry> &m_journal;
    };

    /** @brief Check that a call gave a change of the state to RECEIVING, with no switches */
    void expectReceiving(const JournalEntry &entry)
    {
        const auto *const data = std::get_if<RcSwitchesData>(&entry.told);
        ASSERT_NE(data, nullptr);
        EXPECT_EQ(data->state, RcState::RECEIVING);
        EXPECT_FALSE(data->switches.has_value());
    }

    /** @return The roll, the pitch, the yaw and the throttle */
    std::array<float, 4> valuesOf(const RcSticks &sticks)
    {
        return {sticks.roll, sticks.pitch, sticks.yaw, sticks.throttle};
    }

    /** @brief Check that a call gave the sticks of CHANNELS, at a time */
    void expectSticks(const JournalEntry &entry, act::os::Clock::time_point time)
    {
        const auto *const data = std::get_if<RcSticksData>(&entry.told);
        ASSERT_NE(data, nullptr);
        EXPECT_EQ(data->time, time);
        EXPECT_EQ(valuesOf(data->sticks),
                  valuesOf(scaling::sticksOf(scaling::commandsOf(CHANNELS))));
        EXPECT_EQ(data->channels, CHANNELS);
    }

    /** @brief Check that a call gave the switches of CHANNELS, at a time */
    void expectSwitches(const JournalEntry &entry, act::os::Clock::time_point time)
    {
        const auto *const data = std::get_if<RcSwitchesData>(&entry.told);
        ASSERT_NE(data, nullptr);
        EXPECT_EQ(data->state, RcState::RECEIVING);
        EXPECT_EQ(data->time, time);
        EXPECT_EQ(data->switches, scaling::switchesOf(scaling::commandsOf(CHANNELS)));
    }

    /** @brief The group of the commands */
    constexpr std::string_view COMMANDS = "rc.commands";

    /** @brief The natural rate of the group, in Hz */
    constexpr std::uint16_t NATURAL_HZ = 143;

    /** @brief The scale of the sticks */
    constexpr float STICK_SCALE = 0.0001F;

    /** @brief The names of the channels of the group, in order */
    constexpr std::array<std::string_view, 6> NAMES{
        "roll", "pitch", "yaw", "throttle", "armed", "angle"};

    /** @brief Check a channel of the group, the one of an index */
    void expectChannel(const telemetry::ChannelSpec &channel, std::size_t index)
    {
        SCOPED_TRACE(NAMES.at(index));
        EXPECT_EQ(std::string_view{channel.name}, NAMES.at(index));
        EXPECT_EQ(std::string_view{channel.unit}, "");
        const bool isSwitch = NAMES.at(index) == "armed" || NAMES.at(index) == "angle";
        EXPECT_FLOAT_EQ(channel.scale, isSwitch ? 1.0F : STICK_SCALE);
        EXPECT_FLOAT_EQ(channel.offset, 0.0F);
    }

    /** @brief Check one sample published: the time and the commands of a frame */
    void expectSample(const telemetry::PublishedSample &sample, const RcData &data)
    {
        EXPECT_EQ(sample.time, data.time);
        ASSERT_TRUE(data.commands.has_value());
        const RcCommands commands = data.commands.value_or(RcCommands{});
        const std::array<float, NAMES.size()> expected{commands.roll,
                                                       commands.pitch,
                                                       commands.yaw,
                                                       commands.throttle,
                                                       commands.armed ? 1.0F : 0.0F,
                                                       commands.angle ? 1.0F : 0.0F};
        ASSERT_EQ(sample.values.size(), expected.size());
        for (std::size_t i = 0; i < expected.size(); ++i)
        {
            EXPECT_NEAR(sample.values[i], expected.at(i), STICK_SCALE) << NAMES.at(i);
        }
    }

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class RcManagerTest : public ::testing::Test
    {
      protected:
        /** @param capacity The most events the object of rc holds, the one handled included */
        explicit RcManagerTest(std::size_t capacity = RcManager::QUEUE_CAPACITY)
            : m_events(capacity)
        {
        }

        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
            // The program starts the object, once init() succeeded; here, nothing runs before
            // pump().
            m_events.start(m_manager);
            m_telemetry.turnOn();
        }

        /** @brief Handle the events posted so far, and those they post, in this thread */
        void pump()
        {
            m_events.runUntilIdle();
        }

        /** @brief A valid frame, taken */
        void frame()
        {
            m_backend.receive(CHANNELS);
            pump();
        }

        /** @brief A frame dropped, taken */
        void dropped()
        {
            m_backend.receiveDropped();
            pump();
        }

        /** @brief The frames to come are of another radio, taken */
        void changeSource()
        {
            m_backend.changeSource();
            pump();
        }

        /** @brief Let the system clock run, and take what its timers posted */
        void advance(milliseconds duration)
        {
            m_system.advance(duration);
            pump();
        }

        /** @brief Start the manager, and receive a first frame: RECEIVING */
        void receiving()
        {
            ASSERT_TRUE(m_manager.init());
            frame();
            ASSERT_EQ(m_first.data.back().state, RcState::RECEIVING);
        }

        /** @brief From RECEIVING, let the loss timeout pass: LOST */
        void lost()
        {
            advance(LOSS);
            ASSERT_EQ(m_first.data.back().state, RcState::LOST);
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        time::Clocks m_clocks{.system = m_system, .logical = m_logical};
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{m_clocks, m_sink};
        act::ao::ManualActiveObject<RcEvent> m_events;
        FakeRcBackend m_backend;
        RecordingRcListener m_first;
        RecordingRcListener m_second;
        std::array<AbsRcListener *, 2> m_listeners{&m_first, &m_second};
        telemetry::RecordingTelemetry m_telemetry{m_diag};
        RcManager m_manager{m_clocks, m_diag, m_telemetry.root(), m_events, m_backend, m_listeners};
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class RcManagerSmallQueueTest : public RcManagerTest
    {
      protected:
        /** @brief The object of rc holds one event: the one handled, or one waiting */
        RcManagerSmallQueueTest()
            : RcManagerTest(1)
        {
        }
    };

    TEST_F(RcManagerTest, InitStartsTheBackendAndPostsNothing)
    {
        EXPECT_TRUE(m_manager.init());

        EXPECT_EQ(m_backend.starts, 1U);
        // Nothing is asked of the backend until bytes come.
        EXPECT_EQ(m_events.pending(), 0U);
        pump();
        EXPECT_EQ(m_backend.takes, 0U);
        EXPECT_TRUE(m_first.data.empty());
    }

    TEST_F(RcManagerTest, ABackendThatDoesNotStartFailsInit)
    {
        m_backend.startResult = AbsRcBackend::StartResult::NO_LINE;

        EXPECT_FALSE(m_manager.init());

        EXPECT_EQ(m_backend.starts, 1U);
        EXPECT_EQ(m_sink.linesWith({"ERROR", "not started: no line"}), 1U);
    }

    TEST_F(RcManagerTest, NoFrameStaysStartingAndLogsNothing)
    {
        ASSERT_TRUE(m_manager.init());

        advance(SILENCE);

        EXPECT_TRUE(m_first.data.empty());
        EXPECT_TRUE(m_second.data.empty());
        // Other components log their own start: only the lines of rc count.
        EXPECT_EQ(m_sink.linesWith({" rc: "}), 0U);
    }

    TEST_F(RcManagerTest, TheFirstFrameIsTheChangeThenTheFrame)
    {
        ASSERT_TRUE(m_manager.init());

        frame();

        ASSERT_EQ(m_first.data.size(), 2U);
        EXPECT_EQ(m_first.data[0].state, RcState::RECEIVING);
        EXPECT_FALSE(m_first.data[0].commands.has_value());
        EXPECT_FALSE(m_first.data[0].channels.has_value());
        EXPECT_EQ(m_first.data[1].state, RcState::RECEIVING);
        ASSERT_TRUE(m_first.data[1].commands.has_value());
        ASSERT_TRUE(m_first.data[1].channels.has_value());
        const RcCommands commands = m_first.data[1].commands.value_or(RcCommands{});
        const RcChannels channels = m_first.data[1].channels.value_or(RcChannels{});
        const RcCommands expected = scaling::commandsOf(CHANNELS);
        EXPECT_FLOAT_EQ(commands.roll, expected.roll);
        EXPECT_FLOAT_EQ(commands.pitch, expected.pitch);
        EXPECT_FLOAT_EQ(commands.yaw, expected.yaw);
        EXPECT_FLOAT_EQ(commands.throttle, expected.throttle);
        EXPECT_EQ(commands.armed, expected.armed);
        EXPECT_EQ(commands.angle, expected.angle);
        EXPECT_EQ(channels, CHANNELS);
        EXPECT_EQ(m_sink.linesWith({"INFO", "receiving"}), 1U);
    }

    TEST_F(RcManagerTest, EveryListenerIsCalledInOrder)
    {
        // Two listeners that write to one journal, to see the order across both.
        std::vector<JournalEntry> journal;
        JournalListener first{journal};
        JournalListener second{journal};
        std::array<AbsRcListener *, 2> listeners{&first, &second};
        act::ao::ManualActiveObject<RcEvent> events{RcManager::QUEUE_CAPACITY};
        // Its own tree: that of the fixture has its group already, and takes no more.
        telemetry::SilentTelemetry silent{m_diag};
        RcManager manager{m_clocks, m_diag, silent.root(), events, m_backend, listeners};
        ASSERT_TRUE(manager.init());
        events.start(manager);
        m_logical.advance(FRAME_PERIOD);
        const act::os::Clock::time_point time = m_logical.now();

        m_backend.receive(CHANNELS);
        events.runUntilIdle();

        // The change to every listener, then the sticks to every listener, then the switches.
        ASSERT_EQ(journal.size(), 6U);
        for (std::size_t k = 0; k < journal.size(); ++k)
        {
            EXPECT_EQ(journal.at(k).listener, k % 2 == 0 ? &first : &second) << "call " << k;
        }
        expectReceiving(journal[0]);
        expectReceiving(journal[1]);
        expectSticks(journal[2], time);
        expectSticks(journal[3], time);
        expectSwitches(journal[4], time);
        expectSwitches(journal.back(), time);
    }

    TEST_F(RcManagerTest, LostAfterTheTimeoutAndNotBefore)
    {
        receiving();
        const std::size_t told = m_first.data.size();

        advance(JUST_BEFORE_LOSS);
        EXPECT_EQ(m_first.data.size(), told);
        EXPECT_EQ(m_sink.linesWith({"lost"}), 0U);

        advance(ONE_MS);
        ASSERT_EQ(m_first.data.size(), told + 1);
        EXPECT_EQ(m_first.data.back().state, RcState::LOST);
        EXPECT_FALSE(m_first.data.back().commands.has_value());
        EXPECT_FALSE(m_first.data.back().channels.has_value());
        EXPECT_EQ(m_sink.linesWith({"WARN", "lost", "200 ms"}), 1U);

        // Lost once: nothing more while the radio stays silent.
        advance(SILENCE);
        EXPECT_EQ(m_first.data.size(), told + 1);
    }

    TEST_F(RcManagerTest, FramesKeepTheLinkUp)
    {
        receiving();

        for (int i = 0; i < FRAMES_IN_A_SECOND; ++i)
        {
            advance(FRAME_PERIOD);
            frame();
        }

        EXPECT_EQ(m_first.data.back().state, RcState::RECEIVING);
        EXPECT_EQ(m_sink.linesWith({"lost"}), 0U);
    }

    TEST_F(RcManagerTest, ReceivingAgainAfterALoss)
    {
        receiving();
        lost();
        const std::size_t told = m_first.data.size();

        frame();

        ASSERT_EQ(m_first.data.size(), told + 2);
        EXPECT_EQ(m_first.data[told].state, RcState::RECEIVING);
        EXPECT_FALSE(m_first.data[told].commands.has_value());
        EXPECT_TRUE(m_first.data[told + 1].commands.has_value());
        EXPECT_EQ(m_sink.linesWith({"INFO", "receiving again"}), 1U);

        // The timer runs again: a second loss.
        advance(LOSS);
        EXPECT_EQ(m_first.data.back().state, RcState::LOST);
        EXPECT_EQ(m_sink.linesWith({"lost"}), 2U);
    }

    TEST_F(RcManagerTest, ALossCallAfterAFrameThatCameFirstIsDropped)
    {
        receiving();
        const std::size_t told = m_first.data.size();

        // The timer ends: it posts its call, which the thread has not handled yet.
        m_system.advance(LOSS);
        // A frame arrives before the call is handled: posted after it.
        m_backend.receive(CHANNELS);
        pump();

        ASSERT_EQ(m_first.data.size(), told + 1);
        EXPECT_EQ(m_first.data.back().state, RcState::RECEIVING);
        EXPECT_TRUE(m_first.data.back().commands.has_value());
        EXPECT_EQ(m_sink.linesWith({"lost"}), 0U);

        // The timer runs again from that frame.
        advance(JUST_BEFORE_LOSS);
        EXPECT_EQ(m_first.data.back().state, RcState::RECEIVING);
        advance(ONE_MS);
        EXPECT_EQ(m_first.data.back().state, RcState::LOST);
    }

    TEST_F(RcManagerTest, AChangeOfSourceLosesTheLinkAtOnce)
    {
        receiving();
        const std::size_t told = m_first.data.size();

        changeSource();

        ASSERT_EQ(m_first.data.size(), told + 1);
        EXPECT_EQ(m_first.data.back().state, RcState::LOST);
        EXPECT_FALSE(m_first.data.back().commands.has_value());
        EXPECT_EQ(m_sink.linesWith({"WARN", "lost", "another radio"}), 1U);

        // The timer of the loss is stopped: it is lost once.
        advance(SILENCE);
        EXPECT_EQ(m_first.data.size(), told + 1);
    }

    TEST_F(RcManagerTest, AChangeOfSourceThenAFrameInTheSameTake)
    {
        receiving();
        const std::size_t told = m_first.data.size();
        const std::size_t takes = m_backend.takes;

        m_backend.changeSource();
        m_backend.receive(CHANNELS);
        pump();

        // The arm switch of the new radio is on: the loss comes before the frame that says so.
        ASSERT_EQ(m_backend.takes, takes + 1);
        ASSERT_EQ(m_first.data.size(), told + 3);
        EXPECT_EQ(m_first.data.at(told).state, RcState::LOST);
        EXPECT_FALSE(m_first.data.at(told).commands.has_value());
        EXPECT_EQ(m_first.data.at(told + 1).state, RcState::RECEIVING);
        EXPECT_FALSE(m_first.data.at(told + 1).commands.has_value());
        EXPECT_EQ(m_first.data.at(told + 2).state, RcState::RECEIVING);
        EXPECT_TRUE(m_first.data.at(told + 2).commands.value_or(RcCommands{}).armed);

        // The timer runs again from that frame.
        advance(JUST_BEFORE_LOSS);
        EXPECT_EQ(m_first.data.back().state, RcState::RECEIVING);
        advance(ONE_MS);
        EXPECT_EQ(m_first.data.back().state, RcState::LOST);
    }

    TEST_F(RcManagerTest, AChangeOfSourceWithNoLinkSaysNothing)
    {
        ASSERT_TRUE(m_manager.init());
        changeSource();
        EXPECT_TRUE(m_first.data.empty());
        EXPECT_EQ(m_sink.linesWith({" rc: "}), 0U);

        frame();
        lost();
        const std::size_t told = m_first.data.size();
        const std::size_t lines = m_sink.linesWith({" rc: "});

        changeSource();

        EXPECT_EQ(m_first.data.size(), told);
        EXPECT_EQ(m_sink.linesWith({" rc: "}), lines);
    }

    TEST_F(RcManagerTest, ALossCallThatWaitsBehindAChangeOfSourceIsDropped)
    {
        receiving();
        const std::size_t told = m_first.data.size();

        // The timer ends: it posts its call, which takes the change first once it is handled.
        m_system.advance(LOSS);
        m_backend.changeSource();
        pump();

        ASSERT_EQ(m_first.data.size(), told + 1);
        EXPECT_EQ(m_first.data.back().state, RcState::LOST);
        EXPECT_EQ(m_sink.linesWith({"lost"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"lost", "another radio"}), 1U);
    }

    TEST_F(RcManagerTest, TheLostLineCountsTheFramesDropped)
    {
        receiving();
        advance(BEFORE_DROPS);
        dropped();
        dropped();
        dropped();

        advance(AFTER_DROPS);

        EXPECT_EQ(m_first.data.back().state, RcState::LOST);
        EXPECT_EQ(m_sink.linesWith({"WARN", "lost", "200 ms", "3 frames dropped"}), 1U);
    }

    TEST_F(RcManagerTest, TheFirstDroppedFrameSinceReceivingIsLoggedOnce)
    {
        receiving();

        dropped();
        dropped();
        dropped();
        EXPECT_EQ(m_sink.linesWith({"WARN", "frame dropped"}), 1U);

        lost();
        frame();
        dropped();
        EXPECT_EQ(m_sink.linesWith({"WARN", "frame dropped"}), 2U);
    }

    TEST_F(RcManagerTest, AValidFrameBetweenTwoDropsKeepsTheRunAndStartsTheCountAgain)
    {
        receiving();
        dropped();
        frame();
        dropped();

        advance(LOSS);

        EXPECT_EQ(m_first.data.back().state, RcState::LOST);
        // The run of dropped frames lasts from RECEIVING, not from the last valid frame.
        EXPECT_EQ(m_sink.linesWith({"WARN", "frame dropped"}), 1U);
        // The lost line counts the frames dropped since the last valid frame only.
        EXPECT_EQ(m_sink.linesWith({"WARN", "lost", "200 ms, 1 frames dropped"}), 1U);
    }

    TEST_F(RcManagerTest, BytesThatComeTwiceBeforeTheThreadAreTakenOnce)
    {
        ASSERT_TRUE(m_manager.init());

        // Two interrupts before the thread runs: one event waits, and takes both frames.
        m_backend.receive(CHANNELS);
        m_backend.receive(CHANNELS);
        EXPECT_EQ(m_events.pending(), 1U);
        pump();

        EXPECT_EQ(m_backend.takes, 1U);
        // The change, then the two frames.
        EXPECT_EQ(m_first.data.size(), 3U);
    }

    TEST_F(RcManagerTest, ALossCallOfAStartStartedAgainSinceIsDropped)
    {
        receiving();
        // The pass has taken the call of the timer when a frame starts it again.
        m_system.beforeNextCall(Action::Of([this] { frame(); }));
        m_system.advance(LOSS);
        pump();

        EXPECT_EQ(m_first.data.back().state, RcState::RECEIVING);
        EXPECT_EQ(m_sink.linesWith({"lost"}), 0U);
    }

    TEST_F(RcManagerSmallQueueTest, BytesRefusedArePostedAtTheNextInterrupt)
    {
        ASSERT_TRUE(m_manager.init());
        m_backend.receive(CHANNELS);
        pump();
        ASSERT_EQ(m_first.data.size(), 2U);
        // The call of the timer fills the queue: the bytes are refused, and counted.
        m_system.advance(LOSS);
        m_backend.receive(CHANNELS);
        EXPECT_EQ(m_events.refusedCount(), 1U);

        // The call takes the frame that came first: the link stays up.
        pump();
        EXPECT_EQ(m_first.data.size(), 3U);
        EXPECT_EQ(m_first.data.back().state, RcState::RECEIVING);

        // The flag of the bytes refused was cleared: the next bytes are posted, and taken.
        m_backend.receive(CHANNELS);
        EXPECT_EQ(m_events.pending(), 1U);
        pump();
        EXPECT_EQ(m_first.data.size(), 4U);
        EXPECT_EQ(m_events.refusedCount(), 1U);
    }

    TEST_F(RcManagerTest, MakesItsGroups)
    {
        const telemetry::TelemetryGroup *group = m_telemetry.group(COMMANDS);
        ASSERT_NE(group, nullptr);
        EXPECT_EQ(group->naturalHz(), NATURAL_HZ);
        ASSERT_EQ(group->channels().size(), NAMES.size());
        for (std::size_t i = 0; i < NAMES.size(); ++i)
        {
            expectChannel(group->channels()[i], i);
        }
    }

    TEST_F(RcManagerTest, PublishesTheFirstFrameOnce)
    {
        receiving();

        // The frame changes the state too: one sample, not two.
        ASSERT_EQ(m_first.data.size(), 2U);
        const std::vector<telemetry::PublishedSample> samples = m_telemetry.samplesOf(COMMANDS);
        ASSERT_EQ(samples.size(), 1U);
        expectSample(samples.back(), m_first.data.back());
    }

    TEST_F(RcManagerTest, PublishesEachFrameArmedOrNot)
    {
        receiving();
        RcChannels disarmed = CHANNELS;
        disarmed.at(ARM_CHANNEL - 1) = CHANNEL_MIN_US;

        m_logical.advance(FRAME_PERIOD);
        m_backend.receive(disarmed);
        pump();

        const std::vector<telemetry::PublishedSample> samples = m_telemetry.samplesOf(COMMANDS);
        ASSERT_EQ(samples.size(), 2U);
        expectSample(samples.back(), m_first.data.back());
        EXPECT_FLOAT_EQ(samples.front().values.at(4), 1.0F);
        EXPECT_FLOAT_EQ(samples.back().values.at(4), 0.0F);
    }

    TEST_F(RcManagerTest, PublishesNothingAtTheLoss)
    {
        receiving();
        m_logical.advance(LOSS);

        lost();

        EXPECT_EQ(m_telemetry.samplesOf(COMMANDS).size(), 1U);
    }

    TEST_F(RcManagerTest, TellsTheListenersFirst)
    {
        receiving();
        // What is published at each call of the last listener.
        std::vector<std::size_t> published;
        m_second.whenTold = [&] { published.push_back(m_telemetry.samplesOf(COMMANDS).size()); };

        m_logical.advance(FRAME_PERIOD);
        frame();

        // One call, before the commands it tells go out.
        EXPECT_EQ(published, (std::vector<std::size_t>{1U}));
        EXPECT_EQ(m_telemetry.samplesOf(COMMANDS).size(), 2U);
    }

} // namespace
} // namespace quadrille::rc
