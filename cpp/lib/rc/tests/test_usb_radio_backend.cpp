#include "capture_log_sink.hpp"
#include "fake_usb_radio_port.hpp"
#include "recording_rc_listener.hpp"
#include "silent_telemetry.hpp"

#include "diag/services/diag_manager.hpp"
#include "rc/constants/rc_constants.hpp"
#include "rc/linux/usb_radio_backend.hpp"
#include "rc/linux/usb_radio_channels.hpp"
#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_profile.hpp"
#include "rc/linux/usb_radio_state.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/models/rc_data.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "rc/services/rc_manager.hpp"
#include "rc/types/rc_event.hpp"
#include "rc/types/rc_state.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/manual_active_object.hpp>
#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>
#include <act_timer/timer_manager.hpp>

#include <linux/input-event-codes.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <thread>
#include <vector>

namespace quadrille::rc
{
namespace
{

    using std::chrono::milliseconds;

    constexpr milliseconds ONE_MS{1};
    /** @brief The time between two frames */
    constexpr milliseconds A_BEAT{7};
    constexpr milliseconds A_WHILE{100};
    constexpr milliseconds HUNDRED_BEATS{700};
    /** @brief The time between two transfers of a radio that is on */
    constexpr milliseconds TRANSFER_PERIOD{100};
    constexpr milliseconds ONE_SECOND{1000};
    constexpr milliseconds FIVE_SECONDS{5000};
    constexpr milliseconds TEN_SECONDS{10000};
    /** @brief The loss timeout of the spec: pinned here, not read from the constant */
    constexpr milliseconds LOSS{200};
    /** @brief The time without a transfer after which a radio is silent, pinned here too */
    constexpr milliseconds SILENCE{300};

    /** @brief The high end of the range of each axis of the radio of the tests */
    constexpr std::int32_t MOST{254};

    /**
     * @brief The six axes of a radio of 0 to 254, each at a value of its own, all within the travel
     *        of the FS-i6S, its arm switch off
     */
    UsbRadioState radioState()
    {
        constexpr std::int32_t FIRST{20};
        constexpr std::int32_t STEP{30};
        UsbRadioState state;
        std::int32_t value{FIRST};
        for (const std::size_t code : {ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ})
        {
            value += STEP;
            state.axes.at(code) = {.value = value, .min = 0, .max = MOST};
        }
        state.axes.at(ABS_RY) = {.value = FS_I6S_TRAVEL.min, .min = 0, .max = MOST};
        return state;
    }

    /** @brief The same radio, its arm switch on */
    UsbRadioState armedState()
    {
        UsbRadioState state = radioState();
        state.axes.at(ABS_RY) = {.value = FS_I6S_TRAVEL.max, .min = 0, .max = MOST};
        return state;
    }

    // The profiles of USB_RADIO_PROFILES.
    constexpr std::size_t FS_I6S{0};
    constexpr std::size_t XBOX{1};

    /** @brief The gamepad, its sticks and its triggers released, as read on a true one */
    UsbRadioState gamepadState()
    {
        constexpr std::int32_t LEFT_X{494};
        constexpr std::int32_t LEFT_Y{-973};
        constexpr std::int32_t RIGHT_X{-1472};
        constexpr std::int32_t RIGHT_Y{-591};
        const auto axis = [](std::int32_t value, const UsbAxisTravel &travel) {
            return UsbAxis{.value = value, .min = travel.range.min, .max = travel.range.max};
        };
        UsbRadioState state;
        state.axes.at(ABS_X) = axis(LEFT_X, XBOX_STICK_TRAVEL);
        state.axes.at(ABS_Y) = axis(LEFT_Y, XBOX_STICK_TRAVEL);
        state.axes.at(ABS_RX) = axis(RIGHT_X, XBOX_STICK_TRAVEL);
        state.axes.at(ABS_RY) = axis(RIGHT_Y, XBOX_STICK_TRAVEL);
        state.axes.at(ABS_Z) = axis(0, XBOX_TRIGGER_TRAVEL);
        state.axes.at(ABS_RZ) = axis(0, XBOX_TRIGGER_TRAVEL);
        return state;
    }

    /** @brief The same radio, a button down */
    UsbRadioState pressed(UsbRadioState state, std::size_t button)
    {
        state.pressed.set(button);
        return state;
    }

    /** @brief The same radio, its right stick pushed to the right */
    UsbRadioState turned(UsbRadioState state)
    {
        std::optional<UsbAxis> &stick = state.axes.at(ABS_RX);
        stick = {.value = XBOX_STICK_TRAVEL.max,
                 .min = XBOX_STICK_TRAVEL.range.min,
                 .max = XBOX_STICK_TRAVEL.range.max};
        return state;
    }

    /** @brief A listener that counts what it is told, and keeps each frame */
    class RecordingBackendListener final : public AbsRcBackendListener
    {
      public:
        void onReceivedFromInterrupt() override
        {
            ++told;
        }

        void onFrame(const RcChannels &channels) override
        {
            frames.push_back(channels);
        }

        void onFrameDropped() override
        {
            ++dropped;
        }

        void onSourceChanged() override
        {
            ++sources;
            framesBefore.push_back(frames.size());
        }

        std::size_t told{0};            ///< How many times it was told there is something to take
        std::vector<RcChannels> frames; ///< The frames, in order
        std::size_t dropped{0};         ///< The frames dropped
        std::size_t sources{0};         ///< How many times the radio changed
        std::vector<std::size_t> framesBefore; ///< The frames given before each of these changes
    };

    /** @brief A listener that takes its time at each beat, in the thread of real timers */
    class SlowBackendListener final : public AbsRcBackendListener
    {
      public:
        void onReceivedFromInterrupt() override
        {
            constexpr milliseconds SLOWNESS{30};
            ++started;
            started.notify_all();
            std::this_thread::sleep_for(SLOWNESS);
            ++ended;
        }

        void onFrame(const RcChannels & /*channels*/) override
        {
        }

        void onFrameDropped() override
        {
        }

        void onSourceChanged() override
        {
        }

        std::atomic<int> started{0}; ///< The calls started
        std::atomic<int> ended{0};   ///< The calls ended
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class UsbRadioBackendTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
        }

        /** @return How many lines the backend logged */
        [[nodiscard]] std::size_t lines() const
        {
            return m_sink.linesWith({" rc: "});
        }

        /** @brief Have the radio make its transfers: called at each millisecond of a radio that is
         *         on */
        void send(milliseconds passed)
        {
            if (passed % TRANSFER_PERIOD == milliseconds{0})
            {
                m_port.transferCount = m_port.transferCount.value_or(0) + 1;
                m_lastTransfer = m_timers.now();
            }
        }

        act::os::Clock::time_point m_lastTransfer; ///< Of send()
        act::timer::ManualTimerManager m_timers;
        time::Clocks m_clocks{.system = m_timers, .logical = m_timers};
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{m_clocks, m_sink};
        FakeUsbRadioPort m_port;
    };

    /** @brief The backend alone: the test takes each time the listener is told, as rc does */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class UsbRadioBackendAloneTest : public UsbRadioBackendTest
    {
      protected:
        /** @brief Let the time run, and take at each beat */
        void run(milliseconds duration)
        {
            for (milliseconds passed{0}; passed < duration; passed += ONE_MS)
            {
                const std::size_t told = m_listener.told;
                m_timers.advance(ONE_MS);
                if (m_listener.told != told)
                {
                    m_backend.take();
                }
            }
        }

        /** @brief The same, with a radio that sends */
        void runSending(milliseconds duration)
        {
            for (milliseconds passed{0}; passed < duration; passed += ONE_MS)
            {
                send(passed);
                run(ONE_MS);
            }
        }

        /** @brief Start the backend */
        void start()
        {
            ASSERT_EQ(m_backend.start(m_listener), AbsRcBackend::StartResult::OK);
        }

        /** @brief Press a button of the gamepad for a while, then release it for a while */
        void press(std::size_t button)
        {
            m_port.plug(pressed(gamepadState(), button));
            run(A_WHILE);
            m_port.plug(gamepadState());
            run(A_WHILE);
        }

        /**
         * @brief Check that a button held as the gamepad is taken, then released, is not a press,
         *        and that the next press is one
         * @param button The button
         * @param channel The channel of the switch that it plays
         */
        void expectHeldIsNoPress(std::size_t button, std::size_t channel)
        {
            m_port.profileIndex = XBOX;
            start();
            run(A_WHILE);
            // The first thing that Linux tells of it, the button still down.
            m_port.plug(pressed(turned(gamepadState()), button));
            run(A_WHILE);
            m_port.plug(pressed(gamepadState(), button));
            run(A_WHILE);
            m_port.plug(gamepadState());
            run(A_WHILE);

            // A frame at each beat, and the switch never on.
            EXPECT_EQ(m_listener.frames.size(), m_listener.told);
            ASSERT_FALSE(m_listener.frames.empty());
            EXPECT_TRUE(std::ranges::all_of(m_listener.frames, [channel](const RcChannels &frame) {
                return frame.at(channel - 1) == CHANNEL_MIN_US;
            }));

            press(button);
            EXPECT_EQ(lastWidth(channel), CHANNEL_MAX_US);
        }

        /** @return The frames given after a number of them */
        [[nodiscard]] std::vector<RcChannels> framesSince(std::size_t count) const
        {
            return {std::next(m_listener.frames.begin(), static_cast<std::ptrdiff_t>(count)),
                    m_listener.frames.end()};
        }

        /** @return The width of a channel in the last frame */
        [[nodiscard]] std::uint16_t lastWidth(std::size_t channel) const
        {
            return m_listener.frames.back().at(channel - 1);
        }

        RecordingBackendListener m_listener;
        UsbRadioBackend m_backend{m_clocks, m_diag, m_port};
    };

    TEST_F(UsbRadioBackendAloneTest, BeatsWithNothingThatMoves)
    {
        m_port.plug(radioState());
        start();

        run(HUNDRED_BEATS);

        EXPECT_EQ(m_listener.told, 100U);
        // One frame a take, the same all along.
        const std::vector<RcChannels> expected(100U, channelsOf(radioState(), FS_I6S_MAP));
        EXPECT_EQ(m_listener.frames, expected);
        EXPECT_EQ(m_listener.dropped, 0U);
        EXPECT_EQ(m_port.opens, 1U);
    }

    TEST_F(UsbRadioBackendAloneTest, TheFrameFollowsTheRadio)
    {
        m_port.plug(radioState());
        start();
        run(A_WHILE);

        m_port.plug(armedState());
        run(A_WHILE);

        ASSERT_FALSE(m_listener.frames.empty());
        EXPECT_EQ(m_listener.frames.front(), channelsOf(radioState(), FS_I6S_MAP));
        EXPECT_EQ(m_listener.frames.back(), channelsOf(armedState(), FS_I6S_MAP));
        // The arm switch went from off to on, and nothing else moved.
        EXPECT_EQ(m_listener.frames.front().at(ARM_CHANNEL - 1), CHANNEL_MIN_US);
        EXPECT_EQ(m_listener.frames.back().at(ARM_CHANNEL - 1), CHANNEL_MAX_US);
    }

    TEST_F(UsbRadioBackendAloneTest, StartsWithNoRadio)
    {
        start();

        run(TEN_SECONDS);

        EXPECT_TRUE(m_listener.frames.empty());
        EXPECT_GE(m_port.opens, 10U);
        EXPECT_LE(m_port.opens, 11U);
        // A radio plugged in that the user may not open is not told apart: the line says it too.
        EXPECT_EQ(m_sink.linesWith({"no radio", "no joystick that this user may open"}), 1U);
        EXPECT_EQ(lines(), 1U);
    }

    TEST_F(UsbRadioBackendAloneTest, ATakenRadioIsLoggedOnce)
    {
        m_port.plugTaken(radioState());
        start();

        run(FIVE_SECONDS);

        EXPECT_TRUE(m_listener.frames.empty());
        EXPECT_EQ(m_sink.linesWith({"taken by another program"}), 1U);
        EXPECT_EQ(lines(), 1U);

        // The other program ends.
        m_port.plug(radioState());
        run(ONE_SECOND);

        EXPECT_FALSE(m_listener.frames.empty());
        EXPECT_EQ(m_sink.linesWith({"Radio of the test"}), 1U);
        EXPECT_EQ(lines(), 2U);
    }

    TEST_F(UsbRadioBackendAloneTest, AnUnpluggedRadio)
    {
        m_port.plug(radioState());
        start();
        run(A_WHILE);
        const std::size_t before = m_listener.frames.size();
        ASSERT_GT(before, 0U);
        ASSERT_EQ(lines(), 1U);

        m_port.unplug();
        run(FIVE_SECONDS);

        EXPECT_EQ(m_listener.frames.size(), before);
        // The absence that follows is not told apart from it.
        EXPECT_EQ(m_sink.linesWith({"gone"}), 1U);
        EXPECT_EQ(lines(), 2U);

        m_port.plug(radioState());
        run(ONE_SECOND);

        EXPECT_GT(m_listener.frames.size(), before);
        EXPECT_EQ(m_sink.linesWith({"Radio of the test"}), 2U);
        EXPECT_EQ(lines(), 3U);
    }

    TEST_F(UsbRadioBackendAloneTest, NoFrameBeforeTheFirstReport)
    {
        m_port.plugSilent();
        start();

        run(ONE_SECOND);

        EXPECT_GT(m_listener.told, 0U);
        EXPECT_TRUE(m_listener.frames.empty());
        // Held, and not looked for again.
        EXPECT_EQ(m_port.opens, 1U);
        EXPECT_EQ(m_sink.linesWith({"Radio of the test", "move a stick"}), 1U);
        EXPECT_EQ(lines(), 1U);

        m_port.plug(armedState());
        run(A_WHILE);

        // The arm switch is on from the first frame: no frame tells it off, then on.
        ASSERT_FALSE(m_listener.frames.empty());
        EXPECT_EQ(m_listener.frames.front().at(ARM_CHANNEL - 1), CHANNEL_MAX_US);
        EXPECT_EQ(m_port.opens, 1U);
        EXPECT_EQ(lines(), 1U);
    }

    TEST_F(UsbRadioBackendAloneTest, GoneBeforeTheFirstReport)
    {
        m_port.plugSilent();
        start();
        run(A_WHILE);
        ASSERT_EQ(m_port.opens, 1U);

        m_port.unplug();
        run(FIVE_SECONDS);

        EXPECT_TRUE(m_listener.frames.empty());
        EXPECT_EQ(m_sink.linesWith({"gone"}), 1U);
        EXPECT_EQ(lines(), 2U);
        EXPECT_GE(m_port.opens, 5U);

        m_port.plug(radioState());
        run(ONE_SECOND);

        EXPECT_FALSE(m_listener.frames.empty());
    }

    TEST_F(UsbRadioBackendAloneTest, ASilentRadioGivesNoFrame)
    {
        constexpr std::size_t BEATS_OF_A_SILENCE{43};
        m_port.plug(radioState());
        start();
        runSending(ONE_SECOND);
        const std::size_t before = m_listener.frames.size();
        ASSERT_GT(before, 0U);

        // Switched off, its cable plugged in: Linux still gives where its inputs were.
        run(ONE_SECOND);

        const std::size_t silent = m_listener.frames.size();
        EXPECT_LE(silent - before, BEATS_OF_A_SILENCE);

        run(FIVE_SECONDS);

        EXPECT_EQ(m_listener.frames.size(), silent);
        EXPECT_EQ(m_sink.linesWith({"radio silent"}), 1U);
        // Still held: it is not gone.
        EXPECT_EQ(m_port.opens, 1U);

        runSending(ONE_SECOND);

        EXPECT_GT(m_listener.frames.size(), silent);
        EXPECT_EQ(m_sink.linesWith({"radio sends again"}), 1U);
        EXPECT_EQ(lines(), 3U);
        EXPECT_EQ(m_port.opens, 1U);
    }

    TEST_F(UsbRadioBackendAloneTest, ARadioJustTakenIsNotSaidSilent)
    {
        m_port.transferCount = 0;
        m_port.plug(radioState());
        start();

        run(ONE_SECOND);

        EXPECT_TRUE(m_listener.frames.empty());
        EXPECT_EQ(m_sink.linesWith({"radio silent"}), 0U);
        EXPECT_EQ(lines(), 1U);

        runSending(ONE_SECOND);

        EXPECT_FALSE(m_listener.frames.empty());
        // It was never said silent: it does not send again.
        EXPECT_EQ(lines(), 1U);
    }

    TEST_F(UsbRadioBackendAloneTest, ARadioThatComesBackStartsAnew)
    {
        m_port.plug(radioState());
        start();
        runSending(ONE_SECOND);
        m_port.unplug();
        run(ONE_SECOND);
        const std::size_t before = m_listener.frames.size();

        // Back, with a report and no transfer that follows: what Linux knows of it may be old.
        m_port.plug(armedState());
        run(FIVE_SECONDS);

        EXPECT_EQ(m_listener.frames.size(), before);
        EXPECT_EQ(m_sink.linesWith({"radio silent"}), 0U);

        runSending(ONE_SECOND);

        EXPECT_GT(m_listener.frames.size(), before);
    }

    TEST_F(UsbRadioBackendAloneTest, TheChannelsFollowTheMapGiven)
    {
        UsbRadioMap map{};
        map.at(ROLL_CHANNEL - 1) = {.kind = UsbRadioInput::Kind::AXIS, .code = ABS_RZ};
        const std::array<UsbRadioProfile, 1> profiles{{{.map = map}}};
        UsbRadioBackend backend{m_clocks, m_diag, m_port, profiles};
        m_port.plug(radioState());
        ASSERT_EQ(backend.start(m_listener), AbsRcBackend::StartResult::OK);

        backend.take();

        // The port looks for a radio that has the inputs of that map.
        EXPECT_EQ(m_port.lastProfiles.data(), profiles.data());
        EXPECT_EQ(m_port.lastProfiles.size(), profiles.size());
        ASSERT_EQ(m_listener.frames.size(), 1U);
        EXPECT_EQ(m_listener.frames.front(), channelsOf(radioState(), map));
        EXPECT_NE(m_listener.frames.front(), channelsOf(radioState(), FS_I6S_MAP));
    }

    TEST_F(UsbRadioBackendAloneTest, AGamepadThatIsStillIsNotLost)
    {
        m_port.profileIndex = XBOX;
        m_port.transferCount = 1; // and it never moves
        m_port.plugSilent(gamepadState());
        start();

        run(TEN_SECONDS);

        // A frame at each beat, from the first one: nothing is waited for.
        ASSERT_FALSE(m_listener.frames.empty());
        EXPECT_EQ(m_listener.frames.size(), m_listener.told);
        EXPECT_EQ(m_listener.frames.back(), channelsOf(gamepadState(), XBOX_MAP));
        EXPECT_EQ(m_sink.linesWith({"radio silent"}), 0U);
    }

    TEST_F(UsbRadioBackendAloneTest, LbHeldAsTheGamepadIsPluggedInIsNotAPress)
    {
        m_port.plug(pressed(gamepadState(), BTN_TL));
        expectHeldIsNoPress(BTN_TL, ARM_CHANNEL);
    }

    TEST_F(UsbRadioBackendAloneTest, YHeldAsTheGamepadIsPluggedInIsNotAPress)
    {
        m_port.plug(pressed(gamepadState(), BTN_Y));
        expectHeldIsNoPress(BTN_Y, MODE_CHANNEL);
    }

    TEST_F(UsbRadioBackendAloneTest, LbHeldAndToldOnlyOnceAStickMovesIsNotAPress)
    {
        m_port.plugSilent(pressed(gamepadState(), BTN_TL));
        expectHeldIsNoPress(BTN_TL, ARM_CHANNEL);
    }

    TEST_F(UsbRadioBackendAloneTest, APressCountsOnceAStickHasMoved)
    {
        m_port.profileIndex = XBOX;
        m_port.plugSilent(gamepadState());
        start();
        run(A_WHILE);
        m_port.plug(turned(gamepadState()));
        run(A_WHILE);
        ASSERT_FALSE(m_listener.frames.empty());
        EXPECT_EQ(lastWidth(ARM_CHANNEL), CHANNEL_MIN_US);

        for (const std::uint16_t expected : {CHANNEL_MAX_US, CHANNEL_MIN_US})
        {
            m_port.plug(pressed(gamepadState(), BTN_TL));
            run(A_WHILE);
            EXPECT_EQ(lastWidth(ARM_CHANNEL), expected);

            m_port.plug(gamepadState());
            run(A_WHILE);
            EXPECT_EQ(lastWidth(ARM_CHANNEL), expected);
        }
        EXPECT_EQ(lastWidth(MODE_CHANNEL), CHANNEL_MIN_US);
    }

    TEST_F(UsbRadioBackendAloneTest, AGamepadPluggedInAgainIsDisarmedAndInAcro)
    {
        m_port.profileIndex = XBOX;
        m_port.plug(gamepadState());
        start();
        run(A_WHILE);
        press(BTN_TL);
        press(BTN_Y);
        ASSERT_EQ(lastWidth(ARM_CHANNEL), CHANNEL_MAX_US);
        ASSERT_EQ(lastWidth(MODE_CHANNEL), CHANNEL_MAX_US);

        m_port.unplug();
        run(ONE_SECOND);
        const std::size_t before = m_listener.frames.size();
        m_port.plugSilent(gamepadState());
        run(ONE_SECOND);

        ASSERT_GT(m_listener.frames.size(), before);
        const std::vector<RcChannels> expected(m_listener.frames.size() - before,
                                               channelsOf(gamepadState(), XBOX_MAP));
        EXPECT_EQ(framesSince(before), expected);
    }

    TEST_F(UsbRadioBackendAloneTest, EachRadioTakenIsTold)
    {
        m_port.plug(radioState());
        start();
        run(A_WHILE);
        EXPECT_EQ(m_listener.sources, 1U);

        m_port.unplug();
        run(ONE_SECOND);
        const std::size_t before = m_listener.frames.size();
        ASSERT_GT(before, 0U);
        EXPECT_EQ(m_listener.sources, 1U);
        m_port.plug(armedState());
        run(ONE_SECOND);

        EXPECT_GT(m_listener.frames.size(), before);
        // Each one before any frame of its radio.
        EXPECT_EQ(m_listener.sources, 2U);
        EXPECT_EQ(m_listener.framesBefore, (std::vector<std::size_t>{0U, before}));
    }

    TEST_F(UsbRadioBackendAloneTest, ANewerRadioTakesOverWithinASecond)
    {
        m_port.plug(radioState());
        start();
        run(A_WHILE);
        ASSERT_FALSE(m_listener.frames.empty());
        EXPECT_EQ(m_listener.frames.back(), channelsOf(radioState(), FS_I6S_MAP));

        m_port.plugNewer(gamepadState(), XBOX);
        run(ONE_SECOND + A_BEAT);

        EXPECT_EQ(m_listener.frames.back(), channelsOf(gamepadState(), XBOX_MAP));
        // No beat went without a frame.
        EXPECT_EQ(m_listener.frames.size(), m_listener.told);
        EXPECT_EQ(m_listener.sources, 2U);
        EXPECT_EQ(m_sink.linesWith({"radio found"}), 2U);
        EXPECT_EQ(lines(), 2U);
        EXPECT_EQ(m_port.opens, 1U);
    }

    TEST_F(UsbRadioBackendAloneTest, TheOneHeldUnpluggedGivesWayToTheOther)
    {
        m_port.plug(armedState());
        start();
        run(A_WHILE);
        ASSERT_FALSE(m_listener.frames.empty());
        EXPECT_EQ(m_listener.frames.back(), channelsOf(armedState(), FS_I6S_MAP));

        // What is left is the gamepad, which was there before.
        m_port.profileIndex = XBOX;
        m_port.unplug();
        run(A_BEAT);
        m_port.plugSilent(gamepadState());
        run(ONE_SECOND);

        EXPECT_EQ(m_sink.linesWith({"radio gone"}), 1U);
        EXPECT_EQ(m_listener.frames.back(), channelsOf(gamepadState(), XBOX_MAP));
        EXPECT_EQ(m_listener.sources, 2U);
    }

    TEST_F(UsbRadioBackendAloneTest, TheRadioHeldGoesOnWhileNothingNewerIsTaken)
    {
        m_port.plug(radioState());
        start();

        run(FIVE_SECONDS);

        EXPECT_GT(m_listener.told, 0U);
        EXPECT_EQ(m_listener.frames.size(), m_listener.told);
        EXPECT_GE(m_port.newerLooks, 4U);
        EXPECT_LE(m_port.newerLooks, 5U);
        EXPECT_EQ(m_port.lastProfiles.data(), USB_RADIO_PROFILES.data());
        EXPECT_EQ(m_port.opens, 1U);
        EXPECT_EQ(m_listener.sources, 1U);
        EXPECT_EQ(lines(), 1U);
    }

    TEST_F(UsbRadioBackendAloneTest, ANewerRadioTakesOverOneThatGivesNothing)
    {
        // One that waits for its first report.
        m_port.plugSilent();
        start();
        run(A_WHILE);
        ASSERT_TRUE(m_listener.frames.empty());

        m_port.plugNewer(gamepadState(), XBOX);
        run(ONE_SECOND + A_BEAT);

        ASSERT_FALSE(m_listener.frames.empty());
        EXPECT_EQ(m_listener.frames.front(), channelsOf(gamepadState(), XBOX_MAP));

        // One that was switched off with its cable plugged in.
        m_port.plugNewer(radioState(), FS_I6S);
        runSending(2 * ONE_SECOND);
        run(ONE_SECOND);
        ASSERT_EQ(m_sink.linesWith({"radio silent"}), 1U);
        ASSERT_EQ(m_listener.frames.back(), channelsOf(radioState(), FS_I6S_MAP));

        m_port.plugNewer(gamepadState(), XBOX);
        run(ONE_SECOND + A_BEAT);

        EXPECT_EQ(m_listener.frames.back(), channelsOf(gamepadState(), XBOX_MAP));
        EXPECT_EQ(m_listener.sources, 4U);
    }

    TEST_F(UsbRadioBackendAloneTest, ANewerRadioIsNotTakenToSendBecauseTheOldOneDid)
    {
        m_port.plug(radioState());
        start();
        runSending(ONE_SECOND);
        ASSERT_FALSE(m_listener.frames.empty());

        // The next look comes less than SILENCE after the last transfer of the old one, and the
        // new one makes none.
        m_port.plugNewer(armedState(), FS_I6S);
        run(A_WHILE);
        ASSERT_EQ(m_listener.sources, 2U);
        run(ONE_SECOND);

        EXPECT_EQ(m_listener.frames.size(), m_listener.framesBefore.back());
    }

    TEST_F(UsbRadioBackendAloneTest, StopEndsTheBeat)
    {
        m_port.plug(radioState());
        start();
        run(A_WHILE);
        const std::size_t told = m_listener.told;
        const std::size_t frames = m_listener.frames.size();
        ASSERT_GT(told, 0U);

        m_backend.stop();
        run(ONE_SECOND);

        EXPECT_EQ(m_listener.told, told);
        EXPECT_EQ(m_listener.frames.size(), frames);
        EXPECT_EQ(m_listener.dropped, 0U);
    }

    TEST_F(UsbRadioBackendTest, StopWaitsForTheBeatInProgress)
    {
        act::timer::TimerManager timers;
        timers.start({.name = "timers"});
        SlowBackendListener listener;
        UsbRadioBackend backend{{.system = timers, .logical = timers}, m_diag, m_port};
        ASSERT_EQ(backend.start(listener), AbsRcBackend::StartResult::OK);
        listener.started.wait(0);

        backend.stop();

        EXPECT_EQ(listener.ended.load(), listener.started.load());
    }

    TEST_F(UsbRadioBackendAloneTest, StopIsSafeWithNoBeat)
    {
        m_backend.stop();
        start();
        m_backend.stop();
        m_backend.stop();

        run(ONE_SECOND);

        EXPECT_EQ(m_listener.told, 0U);
    }

    TEST_F(UsbRadioBackendAloneTest, CountsItsFrames)
    {
        start();
        run(A_WHILE);
        EXPECT_EQ(m_backend.counters().validFrames, 0U);

        m_port.plug(radioState());
        run(ONE_SECOND);
        m_port.unplug();
        run(ONE_SECOND);

        EXPECT_GT(m_listener.frames.size(), 0U);
        EXPECT_EQ(m_backend.counters().validFrames, m_listener.frames.size());
        EXPECT_EQ(m_backend.counters().droppedFrames, 0U);
    }

    /** @brief Whether rc says that the arm switch is on */
    bool isArmed(const RcData &data)
    {
        return data.commands.has_value() && data.commands->armed;
    }

    /** @brief Check that a link was lost, and that nothing is armed from there on */
    void expectNoneArmedOnceLost(const std::vector<RcData> &data)
    {
        const auto lost = std::ranges::find(data, RcState::LOST, &RcData::state);
        ASSERT_NE(lost, data.end());
        EXPECT_TRUE(std::none_of(lost, data.end(), isArmed));
    }

    /** @brief The backend under rc: its beat goes through the queue of rc */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class UsbRadioBackendInRcTest : public UsbRadioBackendTest
    {
      protected:
        /** @brief Let the time run, and handle what is posted */
        void run(milliseconds duration)
        {
            for (milliseconds passed{0}; passed < duration; passed += ONE_MS)
            {
                m_timers.advance(ONE_MS);
                m_events.runUntilIdle();
            }
        }

        /** @brief The same, with a radio that sends */
        void runSending(milliseconds duration)
        {
            for (milliseconds passed{0}; passed < duration; passed += ONE_MS)
            {
                send(passed);
                run(ONE_MS);
            }
        }

        act::ao::ManualActiveObject<RcEvent> m_events{RcManager::QUEUE_CAPACITY};
        telemetry::SilentTelemetry m_telemetry{m_diag};
        RecordingRcListener m_listener;
        std::array<AbsRcListener *, 1> m_listeners{&m_listener};
        UsbRadioBackend m_backend{m_clocks, m_diag, m_port};
        RcManager m_manager{m_clocks, m_diag, m_telemetry.root(), m_events, m_backend, m_listeners};
    };

    TEST_F(UsbRadioBackendInRcTest, IsLostByRc)
    {
        m_port.plug(radioState());
        ASSERT_TRUE(m_manager.init());
        m_events.start(m_manager);
        run(ONE_SECOND);
        ASSERT_FALSE(m_listener.data.empty());
        ASSERT_EQ(m_listener.data.back().state, RcState::RECEIVING);
        ASSERT_TRUE(m_listener.data.back().commands.has_value());
        const act::os::Clock::time_point lastFrame = m_listener.data.back().time;
        const std::size_t before = m_listener.data.size();

        m_port.unplug();
        run(ONE_SECOND);

        // Both clocks are the same here: the time of the data is that of the loss.
        ASSERT_EQ(m_listener.data.size(), before + 1);
        EXPECT_EQ(m_listener.data.back().state, RcState::LOST);
        EXPECT_FALSE(m_listener.data.back().commands.has_value());
        EXPECT_EQ(m_listener.data.back().time - lastFrame, LOSS);

        m_port.plug(radioState());
        run(ONE_SECOND);

        ASSERT_GT(m_listener.data.size(), before + 2);
        EXPECT_EQ(m_listener.data.at(before + 1).state, RcState::RECEIVING);
        EXPECT_FALSE(m_listener.data.at(before + 1).commands.has_value());
        EXPECT_EQ(m_listener.data.back().state, RcState::RECEIVING);
        EXPECT_TRUE(m_listener.data.back().commands.has_value());
    }

    TEST_F(UsbRadioBackendInRcTest, ASilentRadioIsLostByRc)
    {
        // A beat, at which the transfer is seen, then another, at which the silence is.
        constexpr milliseconds TWO_BEATS{14};
        m_port.plug(radioState());
        ASSERT_TRUE(m_manager.init());
        m_events.start(m_manager);
        runSending(ONE_SECOND);
        ASSERT_FALSE(m_listener.data.empty());
        ASSERT_EQ(m_listener.data.back().state, RcState::RECEIVING);

        run(ONE_SECOND);

        EXPECT_EQ(m_listener.data.back().state, RcState::LOST);
        EXPECT_FALSE(m_listener.data.back().commands.has_value());
        const auto lost = m_listener.data.back().time - m_lastTransfer;
        EXPECT_LE(lost, SILENCE + LOSS + TWO_BEATS);
        EXPECT_GE(lost, SILENCE + LOSS - TWO_BEATS);

        runSending(ONE_SECOND);

        EXPECT_EQ(m_listener.data.back().state, RcState::RECEIVING);
        EXPECT_TRUE(m_listener.data.back().commands.has_value());
    }

    TEST_F(UsbRadioBackendInRcTest, ANewerRadioWithItsSwitchOnIsNotTheGesture)
    {
        m_port.profileIndex = XBOX;
        m_port.plugSilent(gamepadState());
        ASSERT_TRUE(m_manager.init());
        m_events.start(m_manager);
        run(ONE_SECOND);
        ASSERT_FALSE(m_listener.data.empty());
        ASSERT_EQ(m_listener.data.back().state, RcState::RECEIVING);

        m_port.plugNewer(armedState(), FS_I6S);
        run(2 * ONE_SECOND);

        // Between the last frame with the switch off and the first one with it on, the link was
        // lost.
        const auto armed = std::ranges::find_if(m_listener.data, isArmed);
        ASSERT_NE(armed, m_listener.data.end());
        ASSERT_GE(armed - m_listener.data.begin(), 2);
        EXPECT_EQ((armed - 1)->state, RcState::RECEIVING);
        EXPECT_FALSE((armed - 1)->commands.has_value());
        EXPECT_EQ((armed - 2)->state, RcState::LOST);
    }

    TEST_F(UsbRadioBackendInRcTest, LbHeldAsTheGamepadTakesOverDoesNotArm)
    {
        m_port.plug(armedState());
        ASSERT_TRUE(m_manager.init());
        m_events.start(m_manager);
        run(A_WHILE);
        ASSERT_FALSE(m_listener.data.empty());
        ASSERT_TRUE(isArmed(m_listener.data.back()));

        m_port.plugNewer(pressed(gamepadState(), BTN_TL), XBOX);
        run(2 * ONE_SECOND);
        m_port.plug(gamepadState());
        run(A_WHILE);

        // The link of the gamepad is there, and no frame of it is armed.
        expectNoneArmedOnceLost(m_listener.data);
        EXPECT_EQ(m_listener.data.back().state, RcState::RECEIVING);
        EXPECT_TRUE(m_listener.data.back().commands.has_value());

        m_port.plug(pressed(gamepadState(), BTN_TL));
        run(A_WHILE);

        EXPECT_TRUE(isArmed(m_listener.data.back()));
    }

    TEST_F(UsbRadioBackendInRcTest, StaysStartingBeforeTheFirstReport)
    {
        m_port.plugSilent();
        ASSERT_TRUE(m_manager.init());
        m_events.start(m_manager);

        run(ONE_SECOND);

        EXPECT_EQ(m_port.opens, 1U);
        EXPECT_TRUE(m_listener.data.empty());

        m_port.plug(radioState());
        run(A_WHILE);

        ASSERT_FALSE(m_listener.data.empty());
        EXPECT_EQ(m_listener.data.front().state, RcState::RECEIVING);
    }

    TEST_F(UsbRadioBackendInRcTest, StaysLostBeforeTheFirstReport)
    {
        m_port.plug(armedState());
        ASSERT_TRUE(m_manager.init());
        m_events.start(m_manager);
        run(ONE_SECOND);
        m_port.unplug();
        run(ONE_SECOND);
        ASSERT_FALSE(m_listener.data.empty());
        ASSERT_EQ(m_listener.data.back().state, RcState::LOST);
        const std::size_t before = m_listener.data.size();
        const std::size_t opens = m_port.opens;

        // Plugged in again with its arm switch still on, and nothing that moves.
        m_port.plugSilent();
        run(FIVE_SECONDS);

        EXPECT_EQ(m_port.opens, opens + 1);
        EXPECT_EQ(m_listener.data.size(), before);

        m_port.plug(armedState());
        run(A_WHILE);

        ASSERT_GT(m_listener.data.size(), before + 1);
        EXPECT_EQ(m_listener.data.at(before).state, RcState::RECEIVING);
        // No frame of this link has the switch off: it is not the gesture that arms.
        for (std::size_t index = before + 1; index < m_listener.data.size(); ++index)
        {
            ASSERT_TRUE(m_listener.data.at(index).commands.has_value());
            ASSERT_TRUE(m_listener.data.at(index).commands.value_or(RcCommands{}).armed);
        }
    }

} // namespace
} // namespace quadrille::rc
