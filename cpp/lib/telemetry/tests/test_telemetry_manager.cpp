#include "capture_log_sink.hpp"
#include "fake_uplink.hpp"
#include "numbered_channels.hpp"

#include "diag/services/diag_manager.hpp"
#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/constants/telemetry_timings.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/models/rate_entry.hpp"
#include "telemetry/models/sample_queue_buffers.hpp"
#include "telemetry/services/abs_telemetry_uplink.hpp"
#include "telemetry/services/config_assembler.hpp"
#include "telemetry/services/sample_queue.hpp"
#include "telemetry/services/samples_reader.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_manager.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/types/telemetry_event.hpp"
#include "telemetry/utilities/seconds_held.hpp"

#include <act_ao/manual_active_object.hpp>
#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the rates,
    // the times and the counts of the cases are the data of the tests

    using std::chrono::microseconds;
    using std::chrono::milliseconds;
    using SendResult = AbsTelemetryUplink::SendResult;

    constexpr std::uint32_t START = 7;
    constexpr std::size_t SLOTS = 64;
    /** @brief The bytes of each of the two queues, those of the queues of the board */
    constexpr std::size_t QUEUE_SIZE = 1152;
    constexpr std::uint16_t NATURAL_HZ = 1000;
    constexpr std::int64_t MS = 1000;

    constexpr std::array<ChannelSpec, 2> PAIR{
        {{.name = "x", .unit = "m", .scale = 0.01F}, {.name = "y", .unit = "m", .scale = 0.01F}}};

    constexpr std::array<ChannelSpec, 5> FIVE{{{.name = "a", .unit = "m", .scale = 0.01F},
                                               {.name = "b", .unit = "m", .scale = 0.01F},
                                               {.name = "c", .unit = "m", .scale = 0.01F},
                                               {.name = "d", .unit = "m", .scale = 0.01F},
                                               {.name = "e", .unit = "m", .scale = 0.01F}}};

    constexpr std::array<ChannelSpec, 1> ONE{{{.name = "a", .unit = "m", .scale = 0.01F}}};

    act::os::Clock::time_point at(std::int64_t us)
    {
        return act::os::Clock::time_point{microseconds{us}};
    }

    /** @brief An entry of a configuration */
    RateEntry entry(std::string_view path, std::uint16_t hz)
    {
        return RateEntry{.path = path, .hz = hz};
    }

    /** @brief A group that is on */
    GroupLoad load(std::uint16_t hz, std::uint8_t channels, std::uint8_t index)
    {
        return GroupLoad{.hz = hz, .channels = channels, .index = index};
    }

    /** @brief A part of a configuration */
    telemetry_Config part(std::uint32_t number,
                          std::uint8_t index,
                          std::uint8_t parts,
                          std::initializer_list<RateEntry> entries)
    {
        telemetry_Config config = telemetry_Config_init_zero;
        config.number = number;
        config.part = index;
        config.parts = parts;
        for (const RateEntry &entry : entries)
        {
            telemetry_ConfigEntry &out = config.entries[config.entries_count++];
            std::memcpy(out.path, entry.path.data(), entry.path.size());
            out.rate_hz = entry.hz;
        }
        return config;
    }

    /** @brief Check the 25 parts of the description of the group of index 2, of 75 channels,
     *         from `head` on
     *  @return The names they give, in their order */
    std::vector<std::string> namesOfTheWidestParts(const FakeUplink &uplink, std::size_t head)
    {
        std::vector<std::string> names;
        for (std::size_t part = 0; part < 25; ++part)
        {
            const telemetry_Description &described = uplink.descriptions.at(head + part);
            // The group, its channels, the first of the part and those of the part
            EXPECT_EQ((std::array<std::size_t, 4>{described.index,
                                                  described.channel_count,
                                                  described.first_channel,
                                                  described.channels_count}),
                      (std::array<std::size_t, 4>{2, 75, part * 3, 3}));
            for (std::size_t i = 0; i < described.channels_count; ++i)
            {
                names.emplace_back(described.channels[i].name);
            }
        }
        return names;
    }

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class TelemetryManagerTest : public ::testing::Test
    {
      protected:
        /** @param capacity The events the object holds */
        explicit TelemetryManagerTest(std::size_t capacity = TelemetryManager::QUEUE_CAPACITY)
            : m_events(capacity)
        {
        }

        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_manager.init());
            // The program starts the object, once init() succeeded; here, nothing runs before
            // pump(). The start runs at once: it starts the timer of the passes.
            m_events.start(m_manager);
            pump();
        }

        /** @brief Handle the events posted so far, and those they post, in this thread */
        void pump()
        {
            m_events.runUntilIdle();
        }

        /** @brief Let the system clock tick once, and run the thread */
        void pass()
        {
            passAfter(TELEMETRY_PERIOD);
        }

        /** @brief Move the system clock, and run the thread if it was woken */
        void passAfter(act::os::Clock::duration step)
        {
            m_system.advance(step);
            pump();
        }

        /** @brief Publish samples every millisecond, from the time given */
        static void Publish(TelemetryGroup &group, std::int64_t fromMs, std::int64_t count)
        {
            for (std::int64_t i = 0; i < count; ++i)
            {
                group.publish(at((fromMs + i) * MS), {1.0F, 2.0F});
            }
        }

        /** @brief Apply a configuration of one part, and run the thread */
        void apply(std::uint32_t number, std::initializer_list<RateEntry> entries)
        {
            m_manager.takeConfigPart(part(number, 0, 1, entries));
            pump();
        }

        /** @brief The lines logged that hold a text */
        [[nodiscard]] std::size_t linesWith(std::string_view text) const
        {
            std::size_t count = 0;
            for (const std::string &line : m_log.lines)
            {
                if (line.find(text) != std::string::npos)
                {
                    ++count;
                }
            }
            return count;
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        diag::CaptureLogSink m_log;
        diag::DiagManager m_diag{{.system = m_system, .logical = m_logical}, m_log};
        /** @brief The thread of telemetry, run by the test; before the manager, which posts to
         *         it */
        act::ao::ManualActiveObject<TelemetryEvent> m_events;
        FakeUplink m_uplink;
        SampleQueueBuffers<QUEUE_SIZE> m_queues;
        TelemetryManager m_manager{{.system = m_system, .logical = m_logical},
                                   m_diag,
                                   m_events,
                                   m_uplink,
                                   m_queues.storage(),
                                   START,
                                   SLOTS};
        TelemetryNode m_imu{m_manager.createNode("imu")};
        TelemetryGroup m_gyro{m_imu.createGroup("gyro", NATURAL_HZ, PAIR)};
        TelemetryGroup m_accel{m_imu.createGroup("accel", NATURAL_HZ, PAIR)};
    };

    TEST_F(TelemetryManagerTest, NothingIsSentBeforeAConfig)
    {
        Publish(m_gyro, 0, 5);
        pass();
        passAfter(FLUSH_PERIOD);

        EXPECT_EQ(m_uplink.calls(), 0U);
        EXPECT_EQ(m_manager.stats().config, 0U);
    }

    TEST_F(TelemetryManagerTest, AConfigWholeIsAppliedAndDescribed)
    {
        m_manager.takeConfigPart(part(1, 0, 2, {entry("imu.gyro", 500)}));
        EXPECT_EQ(m_events.pending(), 0U);
        EXPECT_EQ(m_gyro.appliedHz(), 0);

        m_manager.takeConfigPart(part(1, 1, 2, {entry("imu.accel", 250)}));
        EXPECT_EQ(m_events.pending(), 1U);
        pump();

        EXPECT_EQ(m_manager.stats().config, 1U);
        EXPECT_EQ(m_gyro.appliedHz(), 500);
        EXPECT_EQ(m_accel.appliedHz(), 250);
        ASSERT_EQ(m_uplink.descriptions.size(), 2U);
        const telemetry_Description &first = m_uplink.descriptions[0];
        EXPECT_EQ(first.start, START);
        EXPECT_EQ(first.config, 1U);
        EXPECT_EQ(first.groups, 2U);
        EXPECT_EQ(first.index, 0U);
        EXPECT_STREQ(first.path, "imu.gyro");
        EXPECT_EQ(first.natural_hz, NATURAL_HZ);
        EXPECT_EQ(first.applied_hz, 500U);
        ASSERT_EQ(first.channels_count, 2U);
        EXPECT_STREQ(first.channels[1].name, "y");
        EXPECT_STREQ(first.channels[1].unit, "m");
        EXPECT_FLOAT_EQ(first.channels[1].scale, 0.01F);
        EXPECT_FLOAT_EQ(first.channels[1].offset, 0.0F);
        EXPECT_EQ(m_uplink.descriptions[1].index, 1U);
        EXPECT_STREQ(m_uplink.descriptions[1].path, "imu.accel");
        EXPECT_GE(linesWith("config 1"), 1U);
        EXPECT_EQ(linesWith("holds about"), 1U);
    }

    TEST_F(TelemetryManagerTest, TheDescriptionHoldsTheOffsetOfEachChannel)
    {
        static constexpr std::array<ChannelSpec, 2> OFFSET_PAIR{
            {{.name = "p", .unit = "Pa", .scale = 0.5F, .offset = 101325.0F},
             {.name = "t", .unit = "degC", .scale = 0.01F, .offset = -40.0F}}};
        const TelemetryGroup baro =
            m_manager.createNode("baro").createGroup("air", NATURAL_HZ, OFFSET_PAIR);

        apply(1, {entry("baro", 50)});

        ASSERT_EQ(m_uplink.descriptions.size(), 3U);
        const telemetry_Description &described = m_uplink.descriptions[2];
        ASSERT_EQ(described.channels_count, 2U);
        EXPECT_FLOAT_EQ(described.channels[0].offset, 101325.0F);
        EXPECT_FLOAT_EQ(described.channels[1].offset, -40.0F);
    }

    TEST_F(TelemetryManagerTest, AnEntryThatNamesNoNodeIsWarned)
    {
        apply(1, {entry("imu.gyro", 500), entry("nowhere", 100)});

        EXPECT_EQ(linesWith("nowhere names no node, ignored"), 1U);
    }

    TEST_F(TelemetryManagerTest, AFullConfigOfTheLongestPathsIsApplied)
    {
        // With its group, a path of 32 characters
        TelemetryNode node = m_manager.createNode("a-component-with-a-long-nam");
        const TelemetryGroup group = node.createGroup("name", NATURAL_HZ, PAIR);
        ASSERT_TRUE(group.isValid());
        const std::string path = "a-component-with-a-long-nam.name";
        ASSERT_EQ(path.size(), PATH_SIZE);
        // 31 paths of 32 characters that name no node, then that of the group
        std::array<std::string, MAX_CONFIG_ENTRIES> paths;
        for (std::size_t i = 0; i + 1 < paths.size(); ++i)
        {
            paths.at(i) = "no-node-" + std::to_string(i);
            paths.at(i).resize(PATH_SIZE, 'x');
        }
        paths.back() = path;

        for (std::size_t index = 0; index < 8; ++index)
        {
            const std::size_t first = index * CONFIG_ENTRIES_PER_PART;
            m_manager.takeConfigPart(part(1,
                                          static_cast<std::uint8_t>(index),
                                          8,
                                          {entry(paths.at(first), 100),
                                           entry(paths.at(first + 1), 100),
                                           entry(paths.at(first + 2), 100),
                                           entry(paths.at(first + 3), 100)}));
        }
        pump();

        EXPECT_EQ(m_manager.stats().config, 1U);
        EXPECT_EQ(group.appliedHz(), 100);
        ASSERT_EQ(m_uplink.descriptions.size(), 3U);
        EXPECT_EQ(std::string_view{m_uplink.descriptions[2].path}, path);
    }

    TEST_F(TelemetryManagerTest, AnEqualConfigKeepsItsNumberAndDescribesAgain)
    {
        apply(1, {entry("imu", 500)});
        ASSERT_EQ(m_uplink.descriptions.size(), 2U);

        apply(2, {entry("imu", 500)});

        EXPECT_EQ(m_manager.stats().config, 1U);
        ASSERT_EQ(m_uplink.descriptions.size(), 4U);
        EXPECT_EQ(m_uplink.descriptions[2].index, 0U);
        EXPECT_EQ(m_uplink.descriptions[3].index, 1U);
        EXPECT_EQ(m_uplink.descriptions[3].config, 1U);
    }

    TEST_F(TelemetryManagerTest, ADifferentConfigTakesTheNextNumber)
    {
        apply(1, {entry("imu", 500)});
        apply(2, {entry("imu", 250)});

        EXPECT_EQ(m_manager.stats().config, 2U);
        EXPECT_EQ(m_gyro.appliedHz(), 250);
    }

    TEST_F(TelemetryManagerTest, APartOfAnotherNumberStartsAgain)
    {
        m_manager.takeConfigPart(part(1, 0, 2, {entry("imu.gyro", 500)}));
        m_manager.takeConfigPart(part(2, 1, 2, {entry("imu.accel", 250)}));
        EXPECT_EQ(m_events.pending(), 0U);

        m_manager.takeConfigPart(part(2, 0, 2, {entry("imu.gyro", 100)}));
        EXPECT_EQ(m_events.pending(), 1U);
        pump();

        EXPECT_EQ(m_gyro.appliedHz(), 100);
        EXPECT_EQ(m_accel.appliedHz(), 250);
    }

    TEST_F(TelemetryManagerTest, AMalformedPartIsLoggedAndDropped)
    {
        m_manager.takeConfigPart(part(1, 3, 2, {entry("imu", 500)}));

        EXPECT_EQ(m_events.pending(), 0U);
        EXPECT_EQ(linesWith("not valid"), 1U);
    }

    TEST_F(TelemetryManagerTest, SamplesGoInRecordsOfTheirConfigAndStart)
    {
        apply(1, {entry("imu", 1000)});
        Publish(m_gyro, 0, 3);
        pass();
        passAfter(FLUSH_PERIOD);

        ASSERT_EQ(m_uplink.samples.size(), 1U);
        EXPECT_EQ(m_uplink.samples[0].start, START);
        EXPECT_EQ(m_uplink.samples[0].config, 1U);
        EXPECT_EQ(m_uplink.samples[0].lost, 0U);
        EXPECT_GT(m_uplink.samples[0].rows.size, 0U);
        EXPECT_EQ(m_manager.stats().recordsSent, 1U);
    }

    TEST_F(TelemetryManagerTest, ARecordLeavesWhenFull)
    {
        apply(1, {entry("imu", 1000)});
        Publish(m_gyro, 0, 30);
        pass();

        EXPECT_EQ(m_uplink.samples.size(), 1U);
        EXPECT_GT(m_uplink.samples[0].rows.size, ROWS_SIZE - 10);
    }

    TEST_F(TelemetryManagerTest, ARecordLeavesAfterTheFlushPeriod)
    {
        apply(1, {entry("imu", 1000)});
        Publish(m_gyro, 0, 2);
        pass();
        EXPECT_EQ(m_uplink.samples.size(), 0U);

        passAfter(FLUSH_PERIOD);

        EXPECT_EQ(m_uplink.samples.size(), 1U);
    }

    TEST_F(TelemetryManagerTest, ARecordRefusedIsCountedInTheNextOne)
    {
        m_uplink.samplesResults.push_back(SendResult::FULL);
        apply(1, {entry("imu", 1000)});
        Publish(m_gyro, 0, 3);
        pass();
        passAfter(FLUSH_PERIOD);
        ASSERT_EQ(m_uplink.samples.size(), 1U);
        EXPECT_EQ(m_manager.stats().recordsSent, 0U);

        Publish(m_gyro, 10, 1);
        pass();
        passAfter(FLUSH_PERIOD);

        ASSERT_EQ(m_uplink.samples.size(), 2U);
        EXPECT_EQ(m_uplink.samples[1].lost, 3U);
        EXPECT_EQ(m_manager.stats().samplesLost, 3U);
        EXPECT_EQ(linesWith("3 samples lost"), 1U);
    }

    TEST_F(TelemetryManagerTest, AFailedRecordIsCountedLostToo)
    {
        m_uplink.samplesResults.push_back(SendResult::FAILED);
        apply(1, {entry("imu", 1000)});
        Publish(m_gyro, 0, 2);
        pass();
        passAfter(FLUSH_PERIOD);

        EXPECT_EQ(m_manager.stats().samplesLost, 2U);
    }

    TEST_F(TelemetryManagerTest, AQueueFullIsCountedLost)
    {
        apply(1, {entry("imu", 1000)});
        constexpr std::size_t FIT = QUEUE_SIZE / (SampleQueue::HEADER_SIZE + (2 * PAIR.size()));
        static_assert(FIT == 82);
        Publish(m_gyro, 0, FIT + 1);
        pass();
        passAfter(FLUSH_PERIOD);

        ASSERT_FALSE(m_uplink.samples.empty());
        std::uint32_t lost = 0;
        for (const telemetry_Samples &record : m_uplink.samples)
        {
            lost += record.lost;
        }
        EXPECT_EQ(lost, 1U);
        EXPECT_EQ(m_uplink.samples[0].lost, 1U);
        EXPECT_EQ(m_manager.stats().queueDropped, 1U);
        EXPECT_EQ(m_manager.stats().samplesLost, 1U);
    }

    TEST_F(TelemetryManagerTest, AWideSampleRefusedLeavesPlaceForASmallOne)
    {
        constexpr std::size_t FIT = QUEUE_SIZE / (SampleQueue::HEADER_SIZE + (2 * FIVE.size()));
        TelemetryGroup five{m_imu.createGroup("five", NATURAL_HZ, FIVE)};
        TelemetryGroup one{m_imu.createGroup("one", NATURAL_HZ, ONE)};
        apply(1, {entry("imu", 1000)});
        for (std::size_t i = 0; i <= FIT; ++i)
        {
            five.publish(at(static_cast<std::int64_t>(i) * MS), {1.0F, 2.0F, 3.0F, 4.0F, 5.0F});
        }
        one.publish(at(0), {1.0F});
        pass();
        passAfter(FLUSH_PERIOD);

        EXPECT_EQ(m_manager.stats().queueDropped, 1U);
        EXPECT_EQ(m_manager.stats().samplesLost, 1U);
        const std::array<std::uint8_t, 4> channels{2, 2, FIVE.size(), ONE.size()};
        std::size_t fives = 0;
        std::size_t ones = 0;
        for (const telemetry_Samples &record : m_uplink.samples)
        {
            SamplesReader reader{record, channels};
            DecodedRow row;
            while (reader.next(row) == SamplesReader::ReadResult::OK)
            {
                fives += (row.mask >> five.index()) & 1U;
                ones += (row.mask >> one.index()) & 1U;
            }
        }
        EXPECT_EQ(fives, FIT);
        EXPECT_EQ(ones, 1U);
    }

    TEST_F(TelemetryManagerTest, AWrongCountOfValuesIsCountedLost)
    {
        apply(1, {entry("imu", 1000)});
        m_gyro.publish(at(0), {1.0F});
        pass();
        passAfter(FLUSH_PERIOD);

        EXPECT_EQ(m_manager.stats().samplesLost, 1U);
        EXPECT_EQ(m_manager.stats().queueDropped, 0U);
    }

    TEST_F(TelemetryManagerTest, ADescriptionRefusedGoesAtTheNextPass)
    {
        m_uplink.descriptionResults.push_back(SendResult::FULL);
        apply(1, {entry("imu", 500)});
        ASSERT_EQ(m_uplink.descriptions.size(), 1U);

        pass();

        ASSERT_EQ(m_uplink.descriptions.size(), 3U);
        EXPECT_EQ(m_uplink.descriptions[0].index, 0U);
        EXPECT_EQ(m_uplink.descriptions[1].index, 0U);
        EXPECT_EQ(m_uplink.descriptions[2].index, 1U);

        pass();
        EXPECT_EQ(m_uplink.descriptions.size(), 3U);
    }

    TEST_F(TelemetryManagerTest, AGroupIsDescribedInParts)
    {
        const TelemetryGroup five{m_imu.createGroup("five", NATURAL_HZ, FIVE)};

        apply(1, {entry("imu", 500)});

        ASSERT_EQ(m_uplink.descriptions.size(), 4U);
        EXPECT_EQ(m_uplink.descriptions[0].channel_count, 2U);
        EXPECT_EQ(m_uplink.descriptions[0].first_channel, 0U);

        const telemetry_Description &head = m_uplink.descriptions[2];
        EXPECT_EQ(head.index, 2U);
        EXPECT_EQ(head.channel_count, 5U);
        EXPECT_EQ(head.first_channel, 0U);
        ASSERT_EQ(head.channels_count, 3U);
        EXPECT_STREQ(head.channels[0].name, "a");
        EXPECT_STREQ(head.channels[2].name, "c");

        const telemetry_Description &tail = m_uplink.descriptions[3];
        EXPECT_EQ(tail.index, 2U);
        EXPECT_EQ(tail.channel_count, 5U);
        EXPECT_EQ(tail.first_channel, 3U);
        ASSERT_EQ(tail.channels_count, 2U);
        EXPECT_STREQ(tail.channels[0].name, "d");
        EXPECT_STREQ(tail.channels[1].name, "e");
        EXPECT_STREQ(tail.path, head.path);
        EXPECT_EQ(tail.natural_hz, head.natural_hz);
        EXPECT_EQ(tail.applied_hz, head.applied_hz);
    }

    TEST_F(TelemetryManagerTest, TheWidestGroupTakesTwentyFiveParts)
    {
        static constexpr auto NAMES = numberedNames<MAX_CHANNELS>();
        static constexpr auto MOST = numberedChannels(NAMES, 0.5F);
        const TelemetryGroup wide{m_imu.createGroup("wide", NATURAL_HZ, MOST)};

        apply(1, {entry("imu", 500)});

        ASSERT_EQ(m_uplink.descriptions.size(), 27U);
        const std::vector<std::string> names = namesOfTheWidestParts(m_uplink, 2);
        ASSERT_EQ(names.size(), MOST.size());
        for (std::size_t channel = 0; channel < names.size(); ++channel)
        {
            EXPECT_EQ(names[channel], MOST.at(channel).name);
        }
    }

    TEST_F(TelemetryManagerTest, APartRefusedGoesAtTheNextPass)
    {
        const TelemetryGroup five{m_imu.createGroup("five", NATURAL_HZ, FIVE)};
        m_uplink.descriptionResults = {SendResult::OK,
                                       SendResult::OK,
                                       SendResult::OK,
                                       SendResult::FULL};
        apply(1, {entry("imu", 500)});
        ASSERT_EQ(m_uplink.descriptions.size(), 4U);

        pass();

        ASSERT_EQ(m_uplink.descriptions.size(), 5U);
        EXPECT_EQ(m_uplink.descriptions[3].first_channel, 3U);
        EXPECT_EQ(m_uplink.descriptions[4].index, 2U);
        EXPECT_EQ(m_uplink.descriptions[4].first_channel, 3U);

        pass();
        EXPECT_EQ(m_uplink.descriptions.size(), 5U);
    }

    TEST_F(TelemetryManagerTest, ANewConfigDescribesFromTheFirstPart)
    {
        const TelemetryGroup five{m_imu.createGroup("five", NATURAL_HZ, FIVE)};
        m_uplink.descriptionResults = {SendResult::OK,
                                       SendResult::OK,
                                       SendResult::OK,
                                       SendResult::FULL};
        apply(1, {entry("imu", 500)});
        ASSERT_EQ(m_uplink.descriptions.size(), 4U);

        apply(2, {entry("imu", 250)});

        ASSERT_EQ(m_uplink.descriptions.size(), 8U);
        EXPECT_EQ(m_uplink.descriptions[4].config, 2U);
        EXPECT_EQ(m_uplink.descriptions[4].index, 0U);
        EXPECT_EQ(m_uplink.descriptions[4].first_channel, 0U);
        EXPECT_EQ(m_uplink.descriptions[6].index, 2U);
        EXPECT_EQ(m_uplink.descriptions[6].first_channel, 0U);
        EXPECT_EQ(m_uplink.descriptions[7].first_channel, 3U);
    }

    TEST_F(TelemetryManagerTest, ANewConfigSendsTheRowsOfTheOldOneFirst)
    {
        apply(1, {entry("imu", 1000)});
        Publish(m_gyro, 0, 2);
        pass();
        ASSERT_EQ(m_uplink.samples.size(), 0U);

        apply(2, {entry("imu", 500)});

        ASSERT_EQ(m_uplink.samples.size(), 1U);
        EXPECT_EQ(m_uplink.samples[0].config, 1U);
        EXPECT_EQ(m_manager.stats().config, 2U);

        Publish(m_gyro, 100, 2);
        pass();
        passAfter(FLUSH_PERIOD);
        ASSERT_EQ(m_uplink.samples.size(), 2U);
        EXPECT_EQ(m_uplink.samples[1].config, 2U);
    }

    TEST_F(TelemetryManagerTest, PublishNeverCallsTheUplink)
    {
        apply(1, {entry("imu", 1000)});
        const std::size_t before = m_uplink.calls();

        Publish(m_gyro, 0, 100);

        EXPECT_EQ(m_uplink.calls(), before);
    }

    TEST_F(TelemetryManagerTest, StopEndsThePasses)
    {
        apply(1, {entry("imu", 1000)});
        Publish(m_gyro, 0, 2);

        m_manager.stop();
        m_system.advance(10 * TELEMETRY_PERIOD);

        // No pass is posted any more: the samples stay queued, and nothing is sent.
        EXPECT_EQ(m_events.pending(), 0U);
        EXPECT_TRUE(m_uplink.samples.empty());
    }

    TEST(TelemetryManagerStart, ThePassesStartWithTheObject)
    {
        act::timer::ManualTimerManager system;
        act::timer::ManualTimerManager logical;
        diag::CaptureLogSink log;
        diag::DiagManager diag{{.system = system, .logical = logical}, log};
        ASSERT_TRUE(diag.init());
        act::ao::ManualActiveObject<TelemetryEvent> events{TelemetryManager::QUEUE_CAPACITY};
        FakeUplink uplink;
        SampleQueueBuffers<QUEUE_SIZE> queues;
        TelemetryManager manager{{.system = system, .logical = logical},
                                 diag,
                                 events,
                                 uplink,
                                 queues.storage(),
                                 START,
                                 SLOTS};

        ASSERT_TRUE(manager.init());
        // The start waits for the object: no pass is due before it runs.
        EXPECT_EQ(events.pending(), 1U);
        system.advance(10 * TELEMETRY_PERIOD);
        EXPECT_EQ(events.pending(), 1U);

        events.start(manager);
        events.runUntilIdle();
        system.advance(TELEMETRY_PERIOD);

        EXPECT_EQ(events.pending(), 1U);
        EXPECT_EQ(events.refusedCount(), 0U);
    }

    TEST_F(TelemetryManagerTest, ManyPassesDueBeforeATurnMakeOnePass)
    {
        // More passes due than the queue holds: the pass due is a wake-up, kept at one.
        constexpr int PERIODS = 3 * static_cast<int>(TelemetryManager::QUEUE_CAPACITY);
        m_system.advance(PERIODS * TELEMETRY_PERIOD);

        EXPECT_EQ(m_events.pending(), 1U);
        EXPECT_EQ(m_events.refusedCount(), 0U);
    }

    TEST_F(TelemetryManagerTest, ManyConfigsWholeBeforeATurnMakeOneWakeUp)
    {
        m_manager.takeConfigPart(part(1, 0, 1, {entry("imu", 500)}));
        m_manager.takeConfigPart(part(2, 0, 1, {entry("imu", 250)}));
        m_manager.takeConfigPart(part(3, 0, 1, {entry("imu", 100)}));

        EXPECT_EQ(m_events.pending(), 1U);
        pump();
        // The last whole is the one applied.
        EXPECT_EQ(m_gyro.appliedHz(), 100);
        EXPECT_EQ(m_manager.stats().config, 1U);
    }

    TEST_F(TelemetryManagerTest, APassDueOfATimerStoppedIsDropped)
    {
        m_uplink.descriptionResults.push_back(SendResult::FULL);
        apply(1, {entry("imu", 500)});
        ASSERT_EQ(m_uplink.descriptions.size(), 1U);
        m_system.advance(TELEMETRY_PERIOD);
        ASSERT_EQ(m_events.pending(), 1U);

        // Stopped once the pass was posted: the pass is stale, and does not run.
        m_manager.stop();
        pump();

        EXPECT_EQ(m_uplink.descriptions.size(), 1U);
    }

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class TelemetryManagerSmallQueueTest : public TelemetryManagerTest
    {
      protected:
        /** @brief The object of telemetry holds one event: the one handled, or one waiting */
        TelemetryManagerSmallQueueTest()
            : TelemetryManagerTest(1)
        {
        }
    };

    TEST_F(TelemetryManagerSmallQueueTest, APassDueRefusedIsPostedAtTheNextOne)
    {
        // The configuration whole fills the queue: the pass due is refused, and counted.
        m_manager.takeConfigPart(part(1, 0, 1, {entry("imu", 500)}));
        m_system.advance(TELEMETRY_PERIOD);
        EXPECT_EQ(m_events.refusedCount(), 1U);
        pump();

        // The flag of the pass due refused was cleared: the next one is posted.
        m_system.advance(TELEMETRY_PERIOD);
        EXPECT_EQ(m_events.pending(), 1U);
        EXPECT_EQ(m_events.refusedCount(), 1U);
    }

    TEST_F(TelemetryManagerSmallQueueTest, AConfigWholeRefusedIsTakenByTheNextPass)
    {
        // A pass due fills the queue: the configuration whole is refused, and counted.
        m_system.advance(TELEMETRY_PERIOD);
        m_manager.takeConfigPart(part(1, 0, 1, {entry("imu", 500)}));
        EXPECT_EQ(m_events.refusedCount(), 1U);

        // The configuration stays whole: the pass waiting takes it.
        pump();
        EXPECT_EQ(m_gyro.appliedHz(), 500);
        EXPECT_EQ(m_manager.stats().config, 1U);

        // The flag of the wake-up refused was cleared: the next whole is posted.
        m_manager.takeConfigPart(part(2, 0, 1, {entry("imu", 250)}));
        EXPECT_EQ(m_events.pending(), 1U);
        pump();
        EXPECT_EQ(m_gyro.appliedHz(), 250);
    }

    /** @brief The times of the rows of a record of samples of two groups of two channels */
    std::vector<std::int64_t> timesOf(const telemetry_Samples &record)
    {
        static constexpr std::array<std::uint8_t, 2> CHANNELS{2, 2};
        SamplesReader reader{record, CHANNELS};
        std::vector<std::int64_t> times;
        DecodedRow row;
        while (reader.next(row) == SamplesReader::ReadResult::OK)
        {
            times.push_back(row.timeUs);
        }
        return times;
    }

    TEST_F(TelemetryManagerTest, APartAfterWholeDoesNotEmptyTheConfig)
    {
        m_manager.takeConfigPart(part(1, 0, 2, {entry("imu.gyro", 500)}));
        m_manager.takeConfigPart(part(1, 1, 2, {entry("imu.accel", 250)}));
        m_manager.takeConfigPart(part(2, 0, 2, {entry("imu.gyro", 100)}));

        pump();

        EXPECT_EQ(m_gyro.appliedHz(), 500);
        EXPECT_EQ(m_accel.appliedHz(), 250);
        EXPECT_EQ(m_manager.stats().config, 1U);
    }

    TEST_F(TelemetryManagerTest, AResendAppliesOnceAndDescribesOnce)
    {
        m_manager.takeConfigPart(part(1, 0, 2, {entry("imu.gyro", 500)}));
        m_manager.takeConfigPart(part(1, 1, 2, {entry("imu.accel", 250)}));
        pump();
        ASSERT_EQ(m_uplink.descriptions.size(), 2U);

        m_manager.takeConfigPart(part(1, 0, 2, {entry("imu.gyro", 500)}));
        EXPECT_EQ(m_events.pending(), 0U);
        m_manager.takeConfigPart(part(1, 1, 2, {entry("imu.accel", 250)}));
        pump();

        EXPECT_EQ(m_uplink.descriptions.size(), 4U);
        EXPECT_EQ(m_manager.stats().config, 1U);
        EXPECT_EQ(m_gyro.appliedHz(), 500);
        EXPECT_EQ(m_accel.appliedHz(), 250);
    }

    TEST_F(TelemetryManagerTest, AFirstConfigWithNothingOnIsOne)
    {
        apply(5, {entry("nowhere", 100)});

        EXPECT_EQ(m_manager.stats().config, 1U);
        ASSERT_EQ(m_uplink.descriptions.size(), 2U);
        EXPECT_EQ(m_uplink.descriptions[0].config, 1U);

        apply(6, {entry("imu", 500)});
        EXPECT_EQ(m_manager.stats().config, 2U);
    }

    TEST_F(TelemetryManagerTest, SamplesKeptBeforeAConfigKeepTheirNumber)
    {
        apply(1, {entry("imu.gyro", 100)});
        Publish(m_gyro, 0, 40);
        m_manager.takeConfigPart(part(2, 0, 1, {entry("imu.gyro", 500)}));
        Publish(m_gyro, 40, 4);
        pump();
        Publish(m_gyro, 100, 10);
        pass();
        passAfter(FLUSH_PERIOD);

        ASSERT_EQ(m_uplink.samples.size(), 2U);
        EXPECT_EQ(m_uplink.samples[0].config, 1U);
        EXPECT_EQ(timesOf(m_uplink.samples[0]),
                  (std::vector<std::int64_t>{0, 10 * MS, 20 * MS, 30 * MS, 40 * MS}));
        EXPECT_EQ(m_uplink.samples[1].config, 2U);
        EXPECT_EQ(timesOf(m_uplink.samples[1]),
                  (std::vector<std::int64_t>{100 * MS, 102 * MS, 104 * MS, 106 * MS, 108 * MS}));
    }

    TEST(ConfigAssembler, APartAfterTheWholeStartsANewAssembly)
    {
        ConfigAssembler assembler;
        EXPECT_EQ(assembler.take(part(1, 0, 2, {entry("a", 1)})), ConfigAssembler::TakeResult::OK);
        EXPECT_EQ(assembler.take(part(1, 1, 2, {entry("b", 2)})),
                  ConfigAssembler::TakeResult::WHOLE);

        EXPECT_EQ(assembler.take(part(1, 0, 2, {entry("c", 3)})), ConfigAssembler::TakeResult::OK);

        ASSERT_EQ(assembler.entries().size(), 2U);
        EXPECT_EQ(assembler.entries()[0].path, "a");
        EXPECT_EQ(assembler.entries()[1].path, "b");
    }

    TEST(SecondsHeld, ThreeGroupsOfThreeChannels)
    {
        const std::array<GroupLoad, 3> groups{{load(250, 3, 0), load(250, 3, 1), load(250, 3, 2)}};

        const std::optional<float> held = estimateSecondsHeld(groups, 64);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        EXPECT_GT(*held, 1.8F);
        EXPECT_LT(*held, 2.1F);
    }

    TEST(SecondsHeld, TheEightGroupsOfTheLoop)
    {
        const std::array<GroupLoad, 8> groups{{load(250, 3, 0),
                                               load(250, 3, 1),
                                               load(250, 3, 2),
                                               load(250, 3, 3),
                                               load(250, 3, 4),
                                               load(250, 3, 5),
                                               load(250, 3, 6),
                                               load(250, 6, 7)}};

        const std::optional<float> held = estimateSecondsHeld(groups, 64);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        EXPECT_GT(*held, 0.65F);
        EXPECT_LT(*held, 0.8F);
    }

    TEST(SecondsHeld, ALightLoadIsBoundedByTheFlushPeriod)
    {
        const std::array<GroupLoad, 1> groups{{load(100, 3, 0)}};

        const std::optional<float> held = estimateSecondsHeld(groups, 64);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        EXPECT_GT(*held, 6.3F);
        EXPECT_LT(*held, 6.5F);
    }

    TEST(SecondsHeld, AWideGroupFillsARecordAlone)
    {
        const std::array<GroupLoad, 1> groups{{load(250, 40, 0)}};

        const std::optional<float> held = estimateSecondsHeld(groups, 64);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        EXPECT_NEAR(*held, 64.0F / 250.0F, 0.001F);
    }

    TEST(SecondsHeld, TheWidestGroupOfTheLastIndex)
    {
        const std::array<GroupLoad, 1> groups{{load(50, 75, 31)}};

        const std::optional<float> held = estimateSecondsHeld(groups, 64);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        EXPECT_NEAR(*held, 64.0F / 50.0F, 0.001F);
    }

    TEST(SecondsHeld, ARowOverSeveralRecords)
    {
        const std::array<GroupLoad, 3> groups{{load(10, 75, 0), load(10, 75, 1), load(10, 75, 2)}};

        const std::optional<float> held = estimateSecondsHeld(groups, 64);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        // 21 whole rows of 3 records each
        EXPECT_NEAR(*held, 2.1F, 0.001F);
    }

    TEST(SecondsHeld, ARecordLeavesBeforeItIsFullAtASlowRate)
    {
        std::array<GroupLoad, 32> groups{};
        for (std::size_t index = 0; index < groups.size(); ++index)
        {
            groups.at(index) = load(5, 3, static_cast<std::uint8_t>(index));
        }

        const std::optional<float> held = estimateSecondsHeld(groups, 64);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        EXPECT_NEAR(*held, 6.4F, 0.01F);
    }

    TEST(SecondsHeld, TheTailOfARowOverThreeRecordsLeavesAlone)
    {
        std::array<GroupLoad, 32> groups{};
        for (std::size_t index = 0; index < groups.size(); ++index)
        {
            groups.at(index) = load(5, 5, static_cast<std::uint8_t>(index));
        }

        const std::optional<float> held = estimateSecondsHeld(groups, 64);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        // 21 whole rows of 3 records each
        EXPECT_NEAR(*held, 4.2F, 0.001F);
    }

    TEST(SecondsHeld, ASlowWideGroupBesideAFastOne)
    {
        const std::array<GroupLoad, 2> groups{{load(1000, 3, 0), load(25, 75, 1)}};

        const std::optional<float> held = estimateSecondsHeld(groups, 64);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        EXPECT_GT(*held, 0.5F);
        EXPECT_LE(*held, 0.65F);
    }

    TEST(SecondsHeld, ARowOfManyRecords)
    {
        std::array<GroupLoad, 32> groups{};
        for (std::size_t index = 0; index < groups.size(); ++index)
        {
            groups.at(index) = load(1, 75, static_cast<std::uint8_t>(index));
        }

        const std::optional<float> held = estimateSecondsHeld(groups, 64);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        EXPECT_NEAR(*held, 2.0F, 0.01F);
    }

    TEST(SecondsHeld, EachGroupAtItsOwnRate)
    {
        const std::array<GroupLoad, 3> groups{{load(250, 3, 0), load(50, 75, 1), load(50, 2, 2)}};

        const std::optional<float> held = estimateSecondsHeld(groups, 64);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        EXPECT_GT(*held, 0.5F);
        EXPECT_LE(*held, 0.65F);
    }

    TEST(SecondsHeld, ManySlowWideGroupsBesideAFastOne)
    {
        std::array<GroupLoad, 21> groups{};
        groups.at(0) = load(1000, 3, 0);
        for (std::size_t index = 1; index < groups.size(); ++index)
        {
            groups.at(index) = load(1, 75, static_cast<std::uint8_t>(index));
        }

        const std::optional<float> held = estimateSecondsHeld(groups, 64);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        EXPECT_GT(*held, 0.7F);
        EXPECT_LE(*held, 0.81F);
    }

    TEST(SecondsHeld, RowsThatShareRecordsAndAreCut)
    {
        const std::array<GroupLoad, 3> groups{
            {load(10, 46, 0), load(100, 12, 1), load(250, 32, 2)}};

        const std::optional<float> held = estimateSecondsHeld(groups, 64);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        EXPECT_NEAR(*held, 0.456F, 0.001F);
    }

    TEST(SecondsHeld, AFirstRowThatIsNotWholeCountsForItsShare)
    {
        std::array<GroupLoad, 32> groups{};
        for (std::size_t index = 0; index < groups.size(); ++index)
        {
            groups.at(index) = load(1, 75, static_cast<std::uint8_t>(index));
        }

        const std::optional<float> held = estimateSecondsHeld(groups, 8);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        EXPECT_NEAR(*held, 8.0F / 32.0F, 0.001F);
    }

    TEST(SecondsHeld, NoSlotHoldsNothing)
    {
        const std::array<GroupLoad, 1> groups{{load(5, 3, 0)}};

        const std::optional<float> held = estimateSecondsHeld(groups, 0);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        EXPECT_EQ(*held, 0.0F);
    }

    TEST(SecondsHeld, NothingOnIsEmpty)
    {
        const std::array<GroupLoad, 2> off{{load(0, 3, 0), load(0, 3, 1)}};

        EXPECT_FALSE(estimateSecondsHeld(off, 64).has_value());
        EXPECT_FALSE(estimateSecondsHeld({}, 64).has_value());
    }

    TEST(ConfigAssembler, PartsInAnyOrderMakeTheWhole)
    {
        ConfigAssembler assembler;

        EXPECT_EQ(assembler.take(part(3, 1, 2, {entry("b", 2)})), ConfigAssembler::TakeResult::OK);
        EXPECT_EQ(assembler.take(part(3, 0, 2, {entry("a", 1)})),
                  ConfigAssembler::TakeResult::WHOLE);

        const std::span<const RateEntry> entries = assembler.entries();
        ASSERT_EQ(entries.size(), 2U);
        EXPECT_EQ(entries[0].path, "a");
        EXPECT_EQ(entries[1].path, "b");
        EXPECT_EQ(entries[1].hz, 2);
        EXPECT_EQ(assembler.number(), 3U);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
