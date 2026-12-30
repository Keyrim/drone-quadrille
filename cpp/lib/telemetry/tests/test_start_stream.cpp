#include "capture_log_sink.hpp"
#include "recording_writer.hpp"

#include "datalink/types/node_id.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"
#include "telemetry/linux/start_stream.hpp"
#include "telemetry/services/samples_packer.hpp"

#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>
#include <pb.h>
#include <pb_decode.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the times,
    // the counts and the rates of the cases are the data of the tests

    using std::chrono::microseconds;
    using WriteResult = AbsTelemetryWriter::WriteResult;

    constexpr datalink::NodeId DRONE = 0xD1;
    constexpr std::uint32_t START = 9;
    constexpr std::int64_t SECOND_US = 1'000'000;

    /** @brief A sample of a group, of the counts given */
    struct Sample
    {
        std::int64_t timeUs;
        std::uint8_t group;
        std::array<std::int16_t, MAX_CHANNELS> counts;
        std::uint8_t channels;
    };

    /** @brief The description of a group of `groups`, with `channels` channels */
    telemetry_Description description(std::uint32_t config,
                                      std::uint8_t index,
                                      std::uint8_t groups,
                                      std::string_view path,
                                      std::uint16_t appliedHz,
                                      std::uint8_t channels)
    {
        telemetry_Description made = telemetry_Description_init_zero;
        made.start = START;
        made.config = config;
        made.groups = groups;
        made.index = index;
        std::memcpy(made.path, path.data(), path.size());
        made.natural_hz = 1000;
        made.applied_hz = appliedHz;
        made.channel_count = channels;
        made.channels_count = channels;
        for (std::uint8_t i = 0; i < channels; ++i)
        {
            made.channels[i].name[0] = static_cast<char>('a' + i);
            std::memcpy(made.channels[i].unit, "u", 1);
            made.channels[i].scale = 0.5F;
        }
        return made;
    }

    /** @brief A part of the description of a group of `channelCount` channels: `channels` of
     *         them, from `first` on, named from 'a' + first */
    telemetry_Description partOf(std::uint32_t config,
                                 std::uint8_t index,
                                 std::uint8_t groups,
                                 std::string_view path,
                                 std::uint16_t appliedHz,
                                 std::uint8_t channelCount,
                                 std::uint8_t first,
                                 std::uint8_t channels)
    {
        telemetry_Description made = description(config, index, groups, path, appliedHz, channels);
        made.channel_count = channelCount;
        made.first_channel = first;
        for (std::uint8_t i = 0; i < channels; ++i)
        {
            made.channels[i].name[0] = static_cast<char>('a' + first + i);
        }
        return made;
    }

    /** @brief A part of `imu.five`, the only group, of 5 channels */
    telemetry_Description fivePart(std::uint32_t config,
                                   std::uint16_t appliedHz,
                                   std::uint8_t first,
                                   std::uint8_t channels)
    {
        return partOf(config, 0, 1, "imu.five", appliedHz, 5, first, channels);
    }

    /** @brief The names of the channels of a group, one after the other */
    std::string namesOf(const GroupInfo &group)
    {
        std::string names;
        for (const ChannelInfo &channel : group.channels)
        {
            names += channel.name;
        }
        return names;
    }

    /** @brief A block of samples, made by the packer as the drone makes it */
    std::vector<std::uint8_t> block(std::uint32_t config,
                                    std::uint32_t lost,
                                    std::initializer_list<Sample> samples)
    {
        std::vector<std::uint8_t> bytes(SAMPLE_BLOCK_SIZE);
        SamplesPacker packer;
        packer.open(bytes, {.start = START, .config = config, .lost = lost});
        for (const Sample &sample : samples)
        {
            const auto counts = std::span{sample.counts}.first(sample.channels);
            const std::span<std::byte> out =
                packer.add(act::os::Clock::time_point{microseconds{sample.timeUs}},
                           sample.group,
                           sample.channels);
            EXPECT_EQ(out.size(), counts.size_bytes());
            std::ranges::copy(std::as_bytes(counts), out.begin());
        }
        bytes.resize(packer.close());
        return bytes;
    }

    /** @brief A sample of group 0, which has two channels */
    Sample gyro(std::int64_t timeUs, std::int16_t first, std::int16_t second = 0)
    {
        return Sample{.timeUs = timeUs, .group = 0, .counts = {first, second}, .channels = 2};
    }

    class StartStreamTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
        }

        /** @brief Give the two descriptions of a configuration: group 0 of two channels, group 1
         *         of one */
        void describeConfig(std::uint32_t config, std::uint16_t hz0, std::uint16_t hz1)
        {
            m_stream.takeDescription(description(config, 0, 2, "imu.gyro", hz0, 2));
            m_stream.takeDescription(description(config, 1, 2, "baro", hz1, 1));
        }

        /** @brief Give every part of a configuration: group 0 of MAX_CHANNELS channels, group 1
         *         of five */
        void describeWideAndFive()
        {
            constexpr std::uint8_t WIDE = MAX_CHANNELS;
            constexpr std::uint8_t PART = CHANNELS_PER_PART;
            for (std::uint8_t first = 0; first < WIDE; first += PART)
            {
                m_stream.takeDescription(partOf(1, 0, 2, "imu.wide", 50, WIDE, first, PART));
            }
            m_stream.takeDescription(partOf(1, 1, 2, "imu.five", 50, 5, 0, PART));
            m_stream.takeDescription(partOf(1, 1, 2, "imu.five", 50, 5, PART, 2));
        }

        /** @brief Count the lines of the log that hold a text */
        [[nodiscard]] std::size_t logged(std::string_view text) const
        {
            return static_cast<std::size_t>(
                std::ranges::count_if(m_log.lines, [text](const std::string &line) {
                    return line.find(text) != std::string::npos;
                }));
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        diag::CaptureLogSink m_log;
        diag::DiagManager m_diag{{.system = m_system, .logical = m_logical}, m_log};
        diag::Logger m_logger{m_diag.createLogger("telemetry")};
        RecordingWriter m_writer;
        StartStream m_stream{m_logger, m_writer, DRONE, START};
    };

    TEST_F(StartStreamTest, SamplesBeforeTheDescriptionAreHeld)
    {
        m_stream.takeSamples(block(1, 0, {gyro(1000, 10, -4)}));
        m_stream.takeDescription(description(1, 0, 2, "imu.gyro", 250, 2));
        m_stream.takeSamples(block(1, 0, {gyro(2000, 20)}));

        // One group of two is still missing: nothing is open, nothing is written
        EXPECT_TRUE(m_writer.opened.empty());

        m_stream.takeDescription(description(1, 1, 2, "baro", 50, 1));
        m_stream.flush();

        ASSERT_EQ(m_writer.opened.size(), 1U);
        const StartInfo &start = m_writer.opened.front();
        EXPECT_EQ(start.drone, DRONE);
        EXPECT_EQ(start.start, START);
        ASSERT_EQ(start.groups.size(), 2U);
        EXPECT_EQ(start.groups.at(0).path, "imu.gyro");
        EXPECT_EQ(start.groups.at(0).naturalHz, 1000);
        EXPECT_EQ(start.groups.at(0).appliedHz, 250);
        ASSERT_EQ(start.groups.at(0).channels.size(), 2U);
        EXPECT_EQ(start.groups.at(0).channels.at(1).name, "b");
        EXPECT_EQ(start.groups.at(0).channels.at(1).unit, "u");
        EXPECT_FLOAT_EQ(start.groups.at(0).channels.at(1).scale, 0.5F);
        EXPECT_EQ(start.groups.at(1).path, "baro");

        // Both records held are written, in time order, once whole
        ASSERT_EQ(m_writer.rows.size(), 2U);
        EXPECT_EQ(m_writer.rows.at(0).timeUs, 1000);
        EXPECT_EQ(m_writer.rows.at(0).config, 1U);
        EXPECT_EQ(m_writer.rows.at(0).samples.at(0).at(0), 10);
        EXPECT_EQ(m_writer.rows.at(0).samples.at(0).at(1), -4);
        EXPECT_EQ(m_writer.rows.at(1).timeUs, 2000);
        EXPECT_EQ(m_writer.closes, 1);
    }

    TEST_F(StartStreamTest, TheOffsetOfAChannelReachesTheStart)
    {
        telemetry_Description part = description(1, 0, 1, "baro", 50, 2);
        // The second channel sets none
        part.channels[0].offset = 101325.0F;

        m_stream.takeDescription(part);
        m_stream.takeSamples(block(1, 0, {gyro(1000, 1)}));
        m_stream.flush();

        ASSERT_EQ(m_writer.opened.size(), 1U);
        const GroupInfo &group = m_writer.opened.front().groups.at(0);
        EXPECT_FLOAT_EQ(group.channels.at(0).offset, 101325.0F);
        EXPECT_FLOAT_EQ(group.channels.at(1).offset, 0.0F);
    }

    TEST_F(StartStreamTest, ADescriptionWithoutTheOffsetReadsItAsZero)
    {
        // As a drone built before the offset sends it: a tag, then its value, a line per field.
        constexpr std::array<std::uint8_t, 32> BYTES{
            0x08, START,                        // start
            0x10, 1,                            // config
            0x18, 1,                            // groups
            0x2A, 4,     'b',  'a',  'r',  'o', // path
            0x30, 50,                           // natural_hz
            0x38, 50,                           // applied_hz
            0x42, 12,                           // a channel, of 12 bytes: the next three lines
            0x0A, 1,     'p',                   // name
            0x12, 2,     'P',  'a',             // unit
            0x1D, 0x00,  0x00, 0x00, 0x3F,      // scale, 0.5; no field 4 follows
            0x48, 1,                            // channel_count
        };
        telemetry_Description part = telemetry_Description_init_zero;
        pb_istream_t stream = pb_istream_from_buffer(BYTES.data(), BYTES.size());
        ASSERT_TRUE(pb_decode(&stream, telemetry_Description_fields, &part));

        m_stream.takeDescription(part);

        ASSERT_EQ(m_writer.opened.size(), 1U);
        const GroupInfo &group = m_writer.opened.front().groups.at(0);
        EXPECT_EQ(group.path, "baro");
        ASSERT_EQ(group.channels.size(), 1U);
        const ChannelInfo &channel = group.channels.front();
        EXPECT_EQ(channel.name, "p");
        EXPECT_FLOAT_EQ(channel.scale, 0.5F);
        EXPECT_FLOAT_EQ(channel.offset, 0.0F);
    }

    TEST_F(StartStreamTest, RowsAreWrittenOnceAWindowOlderThanTheNewest)
    {
        describeConfig(1, 250, 50);

        m_stream.takeSamples(block(1, 0, {gyro(0, 1), gyro(SECOND_US, 2)}));
        EXPECT_TRUE(m_writer.rows.empty());

        m_stream.takeSamples(block(1, 0, {gyro(3 * SECOND_US, 3)}));

        // 0 and 1 s are more than 2 s older than 3 s: the row of 1 s is out, at exactly 2 s too
        ASSERT_EQ(m_writer.rows.size(), 2U);
        EXPECT_EQ(m_writer.rows.at(0).timeUs, 0);
        EXPECT_EQ(m_writer.rows.at(1).timeUs, SECOND_US);
        EXPECT_EQ(m_writer.closes, 0);
        m_stream.flush();
        EXPECT_EQ(m_writer.rows.size(), 3U);
        EXPECT_EQ(m_writer.closes, 1);
    }

    TEST_F(StartStreamTest, TheLostCountGoesOnTheFirstRowOfItsRecord)
    {
        describeConfig(1, 250, 50);

        m_stream.takeSamples(block(1, 5, {gyro(1000, 1), gyro(2000, 2), gyro(3000, 3)}));
        m_stream.flush();

        ASSERT_EQ(m_writer.rows.size(), 3U);
        EXPECT_EQ(m_writer.rows.at(0).lost, 5U);
        EXPECT_EQ(m_writer.rows.at(1).lost, 0U);
        EXPECT_EQ(m_writer.rows.at(2).lost, 0U);
    }

    TEST_F(StartStreamTest, ASplitRowIsOneRow)
    {
        describeConfig(1, 250, 50);
        const Sample baro{.timeUs = 1000, .group = 1, .counts = {7}, .channels = 1};

        // The drone closed a row that would not fit, and opened one of the same time
        m_stream.takeSamples(block(1, 2, {gyro(1000, 1)}));
        m_stream.takeSamples(block(1, 3, {baro}));
        m_stream.flush();

        ASSERT_EQ(m_writer.rows.size(), 1U);
        EXPECT_EQ(m_writer.rows.front().samples.size(), 2U);
        EXPECT_EQ(m_writer.rows.front().samples.at(0).at(0), 1);
        EXPECT_EQ(m_writer.rows.front().samples.at(1).at(0), 7);
        EXPECT_EQ(m_writer.rows.front().lost, 5U);
    }

    TEST_F(StartStreamTest, ARecordThatDoesNotDecodeIsTaken)
    {
        describeConfig(1, 250, 50);
        std::vector<std::uint8_t> cut = block(1, 0, {gyro(1000, 1)});
        cut.pop_back(); // the last count of the group is cut
        // Group 3, which no description gave
        const Sample stranger{.timeUs = 1000, .group = 3, .counts = {1}, .channels = 1};
        const std::vector<std::uint8_t> unknown = block(1, 0, {stranger});

        m_stream.takeSamples(cut);
        m_stream.takeSamples(unknown);
        m_stream.takeSamples(block(1, 0, {gyro(2000, 2)}));
        m_stream.flush();

        // Logged once for the start, the good record written
        EXPECT_EQ(logged("does not decode"), 1U);
        ASSERT_EQ(m_writer.rows.size(), 1U);
        EXPECT_EQ(m_writer.rows.front().timeUs, 2000);
    }

    TEST_F(StartStreamTest, AWideRowSplitInTwoRecordsIsOneRow)
    {
        describeWideAndFive();
        ASSERT_EQ(m_writer.opened.size(), 1U);
        const Sample wide{.timeUs = 1000, .group = 0, .counts = {7}, .channels = MAX_CHANNELS};
        const Sample five{.timeUs = 1000, .group = 1, .counts = {9}, .channels = 5};

        m_stream.takeSamples(block(1, 0, {wide}));
        m_stream.takeSamples(block(1, 0, {five}));
        m_stream.flush();

        ASSERT_EQ(m_writer.rows.size(), 1U);
        const GroundRow &row = m_writer.rows.front();
        ASSERT_EQ(row.samples.size(), 2U);
        EXPECT_EQ(row.samples.at(0).size(), 75U);
        EXPECT_EQ(row.samples.at(0).front(), 7);
        EXPECT_EQ(row.samples.at(1).size(), 5U);
        EXPECT_EQ(row.samples.at(1).front(), 9);
    }

    TEST_F(StartStreamTest, TheRatesOfEachConfigAreGiven)
    {
        describeConfig(1, 250, 50);
        describeConfig(2, 100, 0);

        ASSERT_EQ(m_writer.configs.size(), 2U);
        EXPECT_EQ(m_writer.configs.at(0).first, 1U);
        EXPECT_EQ(m_writer.configs.at(0).second, (std::vector<std::uint16_t>{250, 50}));
        EXPECT_EQ(m_writer.configs.at(1).first, 2U);
        EXPECT_EQ(m_writer.configs.at(1).second, (std::vector<std::uint16_t>{100, 0}));
        EXPECT_EQ(m_writer.opened.size(), 1U);
    }

    TEST_F(StartStreamTest, AConfigIsGivenOnceItsDescriptionIsWhole)
    {
        m_stream.takeDescription(description(2, 0, 2, "imu.gyro", 100, 2));
        m_stream.takeDescription(description(1, 1, 2, "baro", 50, 1));
        // Every group is known, but no configuration is whole
        EXPECT_EQ(m_writer.opened.size(), 1U);
        EXPECT_TRUE(m_writer.configs.empty());

        // A description sent twice changes nothing
        m_stream.takeDescription(description(2, 0, 2, "imu.gyro", 100, 2));
        m_stream.takeDescription(description(2, 1, 2, "baro", 0, 1));

        ASSERT_EQ(m_writer.configs.size(), 1U);
        EXPECT_EQ(m_writer.configs.front().first, 2U);
        EXPECT_EQ(m_writer.configs.front().second, (std::vector<std::uint16_t>{100, 0}));
    }

    TEST_F(StartStreamTest, PastTheCapBlocksAreDropped)
    {
        constexpr auto CAP = static_cast<std::int64_t>(StartStream::MAX_HELD_BLOCKS);
        for (std::int64_t i = 0; i < CAP + 6; ++i)
        {
            m_stream.takeSamples(block(1, 0, {gyro(i * 1000, 1)}));
        }
        EXPECT_EQ(m_stream.blocksDropped(), 6U);
        EXPECT_EQ(logged("dropped"), 1U);

        describeConfig(1, 250, 50);
        m_stream.flush();

        // The first blocks are kept, in order
        ASSERT_EQ(m_writer.rows.size(), StartStream::MAX_HELD_BLOCKS);
        EXPECT_EQ(m_writer.rows.front().timeUs, 0);
        EXPECT_EQ(m_writer.rows.back().timeUs, (CAP - 1) * 1000);
    }

    TEST_F(StartStreamTest, ABrokenDescriptionIsDropped)
    {
        m_stream.takeDescription(description(1, 5, 2, "imu.gyro", 250, 2)); // index past groups
        m_stream.takeDescription(description(1, 0, 0, "imu.gyro", 250, 2)); // no group
        m_stream.takeDescription(description(1, 0, 2, "imu.gyro", 250, 0)); // no channel
        m_stream.takeDescription(description(1, 0, 2, "imu.gyro", 250, 2));
        m_stream.takeDescription(description(1, 1, 3, "baro", 50, 1)); // another count of groups

        EXPECT_TRUE(m_writer.opened.empty());
        EXPECT_GE(logged("description"), 4U);
    }

    TEST_F(StartStreamTest, AFailedOpeningDropsTheRows)
    {
        m_writer.openResult = WriteResult::FAILED;
        describeConfig(1, 250, 50);

        m_stream.takeSamples(block(1, 0, {gyro(1000, 1)}));
        m_stream.takeSamples(block(1, 0, {gyro(2000, 2)}));
        m_stream.flush();

        EXPECT_TRUE(m_writer.rows.empty());
        EXPECT_EQ(logged("cannot open"), 1U);
    }

    TEST_F(StartStreamTest, AFailedWriteIsLoggedOnce)
    {
        describeConfig(1, 250, 50);
        m_writer.writeResult = WriteResult::FAILED;

        m_stream.takeSamples(block(1, 0, {gyro(1000, 1), gyro(2000, 2)}));
        m_stream.flush();

        EXPECT_EQ(m_writer.rows.size(), 2U);
        EXPECT_EQ(logged("cannot write"), 1U);
    }

    TEST_F(StartStreamTest, WriteHeldWritesTheRowsAndLeavesTheFileOpen)
    {
        describeConfig(1, 250, 50);
        m_stream.takeSamples(block(1, 0, {gyro(1000, 1)}));

        m_stream.writeHeld();

        EXPECT_EQ(m_writer.rows.size(), 1U);
        EXPECT_EQ(m_writer.closes, 0);

        // Heard again: it goes on in the same file
        m_stream.takeSamples(block(1, 0, {gyro(2000, 2)}));
        m_stream.flush();
        EXPECT_EQ(m_writer.rows.size(), 2U);
        EXPECT_EQ(m_writer.opened.size(), 1U);
        EXPECT_EQ(m_writer.closes, 1);
    }

    TEST_F(StartStreamTest, AFlushedStreamTakesNothingMore)
    {
        describeConfig(1, 250, 50);
        m_stream.flush();

        m_stream.takeSamples(block(1, 0, {gyro(1000, 1)}));
        m_stream.flush();

        EXPECT_TRUE(m_writer.rows.empty());
        EXPECT_EQ(m_writer.closes, 1);
    }

    TEST_F(StartStreamTest, PartsInAnyOrderMakeTheGroup)
    {
        m_stream.takeDescription(fivePart(1, 100, 3, 2));
        EXPECT_TRUE(m_writer.opened.empty());

        m_stream.takeDescription(fivePart(1, 100, 0, 3));

        ASSERT_EQ(m_writer.opened.size(), 1U);
        ASSERT_EQ(m_writer.opened.front().groups.size(), 1U);
        EXPECT_EQ(namesOf(m_writer.opened.front().groups.front()), "abcde");
    }

    TEST_F(StartStreamTest, APartTwiceIsTakenOnce)
    {
        m_stream.takeDescription(fivePart(1, 100, 0, 3));
        m_stream.takeDescription(fivePart(1, 100, 0, 3));
        EXPECT_TRUE(m_writer.opened.empty());

        m_stream.takeDescription(fivePart(1, 100, 3, 2));

        ASSERT_EQ(m_writer.opened.size(), 1U);
        EXPECT_EQ(namesOf(m_writer.opened.front().groups.front()), "abcde");
    }

    TEST_F(StartStreamTest, PartsOfTwoConfigsCompleteOneAnother)
    {
        m_stream.takeDescription(fivePart(1, 100, 0, 3));
        m_stream.takeDescription(fivePart(2, 50, 3, 2));

        ASSERT_EQ(m_writer.opened.size(), 1U);
        EXPECT_EQ(namesOf(m_writer.opened.front().groups.front()), "abcde");
        ASSERT_EQ(m_writer.configs.size(), 2U);
        EXPECT_EQ(m_writer.configs.at(0).first, 1U);
        EXPECT_EQ(m_writer.configs.at(0).second, (std::vector<std::uint16_t>{100}));
        EXPECT_EQ(m_writer.configs.at(1).first, 2U);
        EXPECT_EQ(m_writer.configs.at(1).second, (std::vector<std::uint16_t>{50}));

        m_stream.takeDescription(fivePart(2, 50, 0, 3));

        EXPECT_EQ(m_writer.opened.size(), 1U);
        EXPECT_EQ(m_writer.configs.size(), 2U);
    }

    TEST_F(StartStreamTest, APartThatDoesNotMatchIsDropped)
    {
        m_stream.takeDescription(fivePart(1, 100, 0, 3));

        m_stream.takeDescription(partOf(1, 0, 1, "imu.other", 100, 5, 3, 2)); // another path
        m_stream.takeDescription(partOf(1, 0, 1, "imu.five", 100, 6, 3, 2));  // another count
        m_stream.takeDescription(fivePart(1, 100, 4, 3)); // past the channels of the group

        EXPECT_EQ(logged("description"), 3U);
        // Each tells what came and what is held: the path alone differs in the first, the count
        // alone in the second, refused for the group, not as too many for any group
        EXPECT_EQ(logged("imu.other of 5 channels where imu.five has 5"), 1U);
        EXPECT_EQ(logged("imu.five of 6 channels where imu.five has 5"), 1U);
        EXPECT_TRUE(m_writer.opened.empty());

        m_stream.takeDescription(fivePart(1, 100, 3, 2));
        ASSERT_EQ(m_writer.opened.size(), 1U);
        EXPECT_EQ(namesOf(m_writer.opened.front().groups.front()), "abcde");
    }

    TEST_F(StartStreamTest, APartOfMoreChannelsThanItsArrayIsDropped)
    {
        telemetry_Description part = fivePart(1, 100, 0, 3);
        part.channels_count = CHANNELS_PER_PART + 1; // within the channels of the group

        m_stream.takeDescription(part);

        EXPECT_EQ(logged("description"), 1U);
        EXPECT_TRUE(m_writer.opened.empty());
    }

    TEST_F(StartStreamTest, ADescriptionWithoutTheCountOfChannelsIsDropped)
    {
        m_stream.takeDescription(partOf(1, 0, 1, "imu.five", 100, 0, 0, 3));

        EXPECT_EQ(logged("description"), 1U);
        EXPECT_TRUE(m_writer.opened.empty());
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
