#include "capture_log_sink.hpp"
#include "fake_uplink.hpp"
#include "manual_clock_driver.hpp"
#include "manual_telemetry_driver.hpp"

#include "diag/services/diag_manager.hpp"
#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/constants/telemetry_timings.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/models/rate_entry.hpp"
#include "telemetry/services/abs_telemetry_uplink.hpp"
#include "telemetry/services/config_assembler.hpp"
#include "telemetry/services/samples_reader.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_manager.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/utilities/seconds_held.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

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
    constexpr std::uint16_t NATURAL_HZ = 1000;
    constexpr std::int64_t MS = 1000;

    constexpr std::array<ChannelSpec, 2> PAIR{
        {{.name = "x", .unit = "m", .scale = 0.01F}, {.name = "y", .unit = "m", .scale = 0.01F}}};

    time::TimePoint<time::LogicalClock> at(std::int64_t us)
    {
        return time::TimePoint<time::LogicalClock>{microseconds{us}};
    }

    /** @brief An entry of a configuration */
    RateEntry entry(std::string_view path, std::uint16_t hz)
    {
        return RateEntry{.path = path, .hz = hz};
    }

    /** @brief A group that is on */
    GroupLoad load(std::uint16_t hz, std::uint8_t channels)
    {
        return GroupLoad{.hz = hz, .channels = channels};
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

    class TelemetryManagerTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_manager.init());
        }

        /** @brief Let the system clock tick once, and run the thread */
        void pass()
        {
            passAfter(TELEMETRY_PERIOD);
        }

        /** @brief Move the system clock, and run the thread if it was woken */
        void passAfter(time::Duration step)
        {
            m_system.advance(step);
            m_driver.runPending();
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
            m_driver.runPending();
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

        time::ManualClockDriver m_system;
        time::ManualClockDriver m_logical;
        time::TimeManager m_time{m_system, m_logical};
        diag::CaptureLogSink m_log;
        diag::DiagManager m_diag{m_time, m_log};
        ManualTelemetryDriver m_driver;
        FakeUplink m_uplink;
        TelemetryManager m_manager{m_time, m_diag, m_driver, m_uplink, START, SLOTS};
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
        EXPECT_FALSE(m_driver.isPending());
        EXPECT_EQ(m_gyro.appliedHz(), 0);

        m_manager.takeConfigPart(part(1, 1, 2, {entry("imu.accel", 250)}));
        EXPECT_TRUE(m_driver.isPending());
        m_driver.runPending();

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
        EXPECT_EQ(m_uplink.descriptions[1].index, 1U);
        EXPECT_STREQ(m_uplink.descriptions[1].path, "imu.accel");
        EXPECT_GE(linesWith("config 1"), 1U);
        EXPECT_EQ(linesWith("holds about"), 1U);
    }

    TEST_F(TelemetryManagerTest, AnEntryThatNamesNoNodeIsWarned)
    {
        apply(1, {entry("imu.gyro", 500), entry("nowhere", 100)});

        EXPECT_EQ(linesWith("nowhere names no node, ignored"), 1U);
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
        EXPECT_FALSE(m_driver.isPending());

        m_manager.takeConfigPart(part(2, 0, 2, {entry("imu.gyro", 100)}));
        EXPECT_TRUE(m_driver.isPending());
        m_driver.runPending();

        EXPECT_EQ(m_gyro.appliedHz(), 100);
        EXPECT_EQ(m_accel.appliedHz(), 250);
    }

    TEST_F(TelemetryManagerTest, AMalformedPartIsLoggedAndDropped)
    {
        m_manager.takeConfigPart(part(1, 3, 2, {entry("imu", 500)}));

        EXPECT_FALSE(m_driver.isPending());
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
        Publish(m_gyro, 0, SAMPLE_QUEUE + 1);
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
        m_manager.stop();

        m_system.advance(TELEMETRY_PERIOD);
        EXPECT_FALSE(m_driver.isPending());
        m_manager.takeConfigPart(part(1, 0, 1, {entry("imu", 500)}));
        EXPECT_FALSE(m_driver.runPending());
        EXPECT_EQ(m_gyro.appliedHz(), 0);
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

        m_driver.runPending();

        EXPECT_EQ(m_gyro.appliedHz(), 500);
        EXPECT_EQ(m_accel.appliedHz(), 250);
        EXPECT_EQ(m_manager.stats().config, 1U);
    }

    TEST_F(TelemetryManagerTest, AResendAppliesOnceAndDescribesOnce)
    {
        m_manager.takeConfigPart(part(1, 0, 2, {entry("imu.gyro", 500)}));
        m_manager.takeConfigPart(part(1, 1, 2, {entry("imu.accel", 250)}));
        m_driver.runPending();
        ASSERT_EQ(m_uplink.descriptions.size(), 2U);

        m_manager.takeConfigPart(part(1, 0, 2, {entry("imu.gyro", 500)}));
        EXPECT_FALSE(m_driver.isPending());
        m_manager.takeConfigPart(part(1, 1, 2, {entry("imu.accel", 250)}));
        m_driver.runPending();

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
        m_driver.runPending();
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
        const std::array<GroupLoad, 3> groups{{load(250, 3), load(250, 3), load(250, 3)}};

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
        const std::array<GroupLoad, 8> groups{{load(250, 3),
                                               load(250, 3),
                                               load(250, 3),
                                               load(250, 3),
                                               load(250, 3),
                                               load(250, 3),
                                               load(250, 3),
                                               load(250, 6)}};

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
        const std::array<GroupLoad, 1> groups{{load(100, 3)}};

        const std::optional<float> held = estimateSecondsHeld(groups, 64);

        if (!held.has_value())
        {
            FAIL() << "nothing is on";
        }
        EXPECT_GT(*held, 6.3F);
        EXPECT_LT(*held, 6.5F);
    }

    TEST(SecondsHeld, NothingOnIsEmpty)
    {
        const std::array<GroupLoad, 2> off{{load(0, 3), load(0, 3)}};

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

    TEST(ConfigAssembler, AWholeOfTooManyEntriesIsMalformed)
    {
        ConfigAssembler assembler;
        const std::initializer_list<RateEntry> five{entry("a", 1),
                                                    entry("b", 1),
                                                    entry("c", 1),
                                                    entry("d", 1),
                                                    entry("e", 1)};
        for (std::uint8_t index = 0; index < 6; ++index)
        {
            EXPECT_EQ(assembler.take(part(1, index, 7, five)), ConfigAssembler::TakeResult::OK);
        }

        EXPECT_EQ(assembler.take(part(1, 6, 7, five)), ConfigAssembler::TakeResult::MALFORMED);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
