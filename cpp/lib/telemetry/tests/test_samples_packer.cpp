#include "owned_sample.hpp"

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/services/samples_packer.hpp"
#include "telemetry/services/samples_reader.hpp"
#include "telemetry/utilities/counts.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "pb_encode.h"
#include "telemetry.pb.h"

#include <act_os/clock.hpp>

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    using std::chrono::microseconds;

    /** @brief The channels of the groups 0 to 7 of the tests that split a row */
    constexpr std::array<std::uint8_t, 8> SPLIT_CHANNELS{3, 3, 4, 4, 3, 3, 3, 4};
    constexpr std::int16_t BASE_A = 10;                        ///< The first count of a group
    constexpr std::int16_t BASE_B = 20;                        ///< The first count of another group
    constexpr std::int16_t BASE_C = 5;                         ///< The first count of a third
    constexpr std::int64_t LATER_US = 5000;                    ///< A time, then one before it
    constexpr std::int64_t EARLIER_US = 3000;                  ///< A time before LATER_US
    constexpr std::int64_t STEP_US = 1000;                     ///< The time between two rows
    constexpr std::int64_t THIRD_TIME_US = 3 * STEP_US;        ///< The time of the third row
    constexpr std::int64_t FAR_US = 9'000'000'000'000'000'000; ///< A time far from zero
    constexpr std::int64_t BIG_STEP_US = 1'000'000'000'000;    ///< A step that takes many bytes
    constexpr std::int16_t LOW_COUNT = -30000;                 ///< A count that takes two bytes
    constexpr std::size_t MIN_FULL_ROWS_SIZE = 150;            ///< The least a full record holds
    constexpr std::uint32_t ALL_SPLIT_GROUPS = 0xFF; ///< The mask of the 8 groups of the split
    constexpr std::uint8_t FEW_GROUPS = 3;           ///< The groups of the rows of 3 groups
    constexpr std::uint8_t FILL_CHANNELS = 5; ///< The channels of the samples that fill a record
    constexpr std::uint8_t LAST_GROUP = MAX_GROUPS - 1; ///< The group whose mask takes most bytes
    constexpr std::size_t WIDEST_ROW_SIZE = 156;        ///< Time 1, mask 5, 75 counts of 2
    constexpr std::uint32_t START = 7;                  ///< A start
    constexpr std::uint32_t CONFIG = 3;                 ///< A configuration
    constexpr std::uint32_t LOST = 12;
    constexpr std::int64_t FIRST_TIME_US =
        4242; ///< A time                  ///< A count of samples lost

    /** @brief A sample of group `group` at `timeUs`, its counts `base`, `base + 1`... */
    OwnedSample makeSample(std::uint8_t group,
                           std::uint8_t channels,
                           std::int64_t timeUs,
                           std::int16_t base = 0)
    {
        OwnedSample sample{.time = act::os::Clock::time_point{microseconds{timeUs}},
                           .group = group,
                           .counts = {}};
        for (std::uint8_t channel = 0; channel < channels; ++channel)
        {
            sample.counts.push_back(static_cast<std::int16_t>(base + channel));
        }
        return sample;
    }

    /** @brief Where the next sample of the split rows goes: its group and its time */
    struct Cursor
    {
        std::uint8_t group{};         ///< The group of the next sample
        std::int64_t timeUs{STEP_US}; ///< Its time
    };

    /** @brief Add the sample of the cursor, and move the cursor on when it is accepted */
    bool addAtCursor(SamplesPacker &packer, Cursor &cursor)
    {
        if (packer.add(
                makeSample(cursor.group, SPLIT_CHANNELS.at(cursor.group), cursor.timeUs).view()) !=
            SamplesPacker::AddResult::OK)
        {
            return false;
        }
        if (++cursor.group == SPLIT_CHANNELS.size())
        {
            cursor.group = 0;
            cursor.timeUs += STEP_US;
        }
        return true;
    }

    /** @brief Every row of a record, read back */
    std::vector<DecodedRow> readAll(const telemetry_Samples &record,
                                    std::span<const std::uint8_t> channelsOfGroup)
    {
        std::vector<DecodedRow> rows;
        SamplesReader reader{record, channelsOfGroup};
        DecodedRow row;
        while (reader.next(row) == SamplesReader::ReadResult::OK)
        {
            rows.push_back(row);
        }
        return rows;
    }

    TEST(TelemetryCountsTest, ToCountRoundsToTheNearest)
    {
        EXPECT_EQ(toCount(1.004F, 0.01F), 100);
        EXPECT_EQ(toCount(1.006F, 0.01F), 101);
        EXPECT_EQ(toCount(-1.006F, 0.01F), -101);
    }

    TEST(TelemetryCountsTest, ToCountSaturates)
    {
        EXPECT_EQ(toCount(1e9F, 1.0F), 32767);
        EXPECT_EQ(toCount(-1e9F, 1.0F), -32768);
        EXPECT_EQ(toCount(NAN, 1.0F), 0);
    }

    TEST(TelemetryCountsTest, FromCountScales)
    {
        EXPECT_FLOAT_EQ(fromCount(101, 0.01F), 1.01F);
        EXPECT_FLOAT_EQ(fromCount(-5, 2.0F), -10.0F);
    }

    /** @brief The counts of a group of a row, to compare them */
    std::vector<std::int16_t> countsOf(const DecodedRow &row, std::size_t group)
    {
        const std::span<const std::int16_t> counts = row.countsOf(group);
        return {counts.begin(), counts.end()};
    }

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class TelemetrySamplesPackerTest : public ::testing::Test
    {
      protected:
        /** @brief Fill a record with the split rows, up to the sample that answers FULL */
        Cursor fillFirstRecord()
        {
            m_packer.begin(1, 1);
            Cursor cursor;
            while (cursor.timeUs <= THIRD_TIME_US && addAtCursor(m_packer, cursor))
            {
            }
            return cursor;
        }

        /** @brief Add the samples of the third time that are left; whether all were accepted */
        bool addRestOfThirdTime(Cursor &cursor)
        {
            while (cursor.timeUs <= THIRD_TIME_US)
            {
                if (!addAtCursor(m_packer, cursor))
                {
                    return false;
                }
            }
            return true;
        }

        SamplesPacker m_packer;
    };

    TEST_F(TelemetrySamplesPackerTest, SamplesOfOneTimeMakeOneRow)
    {
        m_packer.begin(1, 1);
        ASSERT_EQ(m_packer.add(makeSample(0, 3, STEP_US, BASE_A).view()),
                  SamplesPacker::AddResult::OK);
        ASSERT_EQ(m_packer.add(makeSample(1, 3, STEP_US, BASE_B).view()),
                  SamplesPacker::AddResult::OK);
        const telemetry_Samples &record = m_packer.finish(0);

        const std::array<std::uint8_t, 2> channels{3, 3};
        SamplesReader reader{record, channels};
        DecodedRow row;
        ASSERT_EQ(reader.next(row), SamplesReader::ReadResult::OK);
        EXPECT_EQ(row.timeUs, STEP_US);
        EXPECT_EQ(row.mask, 0b11U);
        EXPECT_EQ(row.countsOf(0)[0], BASE_A);
        EXPECT_EQ(row.countsOf(0)[2], BASE_A + 2);
        EXPECT_EQ(row.countsOf(1)[0], BASE_B);
        EXPECT_EQ(row.countsOf(1)[2], BASE_B + 2);
        EXPECT_EQ(reader.next(row), SamplesReader::ReadResult::END);
    }

    TEST_F(TelemetrySamplesPackerTest, SamplesOfARowComeInAnyOrderOfGroups)
    {
        m_packer.begin(1, 1);
        ASSERT_EQ(m_packer.add(makeSample(2, 3, STEP_US, 30).view()), SamplesPacker::AddResult::OK);
        ASSERT_EQ(m_packer.add(makeSample(0, 2, STEP_US, BASE_A).view()),
                  SamplesPacker::AddResult::OK);
        ASSERT_EQ(m_packer.add(makeSample(1, 1, STEP_US, BASE_B).view()),
                  SamplesPacker::AddResult::OK);

        const std::array<std::uint8_t, 3> channels{2, 1, 3};
        const auto rows = readAll(m_packer.finish(0), channels);
        ASSERT_EQ(rows.size(), 1U);
        const DecodedRow &row = rows.front();
        EXPECT_EQ(row.mask, 0b111U);
        EXPECT_EQ(countsOf(row, 0), (std::vector<std::int16_t>{10, 11}));
        EXPECT_EQ(countsOf(row, 1), (std::vector<std::int16_t>{20}));
        EXPECT_EQ(countsOf(row, 2), (std::vector<std::int16_t>{30, 31, 32}));
        EXPECT_TRUE(row.countsOf(3).empty());
    }

    TEST_F(TelemetrySamplesPackerTest, AGroupTwiceStartsANewRow)
    {
        m_packer.begin(1, 1);
        ASSERT_EQ(m_packer.add(makeSample(0, 2, STEP_US, 1).view()), SamplesPacker::AddResult::OK);
        ASSERT_EQ(m_packer.add(makeSample(0, 2, STEP_US, BASE_C).view()),
                  SamplesPacker::AddResult::OK);
        const std::array<std::uint8_t, 1> channels{2};
        const auto rows = readAll(m_packer.finish(0), channels);
        ASSERT_EQ(rows.size(), 2U);
        EXPECT_EQ(rows.at(0).timeUs, STEP_US);
        EXPECT_EQ(rows.at(1).timeUs, STEP_US);
        EXPECT_EQ(rows.at(0).countsOf(0)[0], 1);
        EXPECT_EQ(rows.at(1).countsOf(0)[0], BASE_C);
    }

    TEST_F(TelemetrySamplesPackerTest, TimesGoingBackwardsAreRead)
    {
        m_packer.begin(1, 1);
        ASSERT_EQ(m_packer.add(makeSample(0, 1, LATER_US).view()), SamplesPacker::AddResult::OK);
        ASSERT_EQ(m_packer.add(makeSample(0, 1, EARLIER_US).view()), SamplesPacker::AddResult::OK);
        const std::array<std::uint8_t, 1> channels{1};
        const auto rows = readAll(m_packer.finish(0), channels);
        ASSERT_EQ(rows.size(), 2U);
        EXPECT_EQ(rows.at(0).timeUs, LATER_US);
        EXPECT_EQ(rows.at(1).timeUs, EARLIER_US);
    }

    TEST_F(TelemetrySamplesPackerTest, TimesFarFromZeroOrNegativeAreRead)
    {
        m_packer.begin(1, 1);
        ASSERT_EQ(m_packer.add(makeSample(0, 1, -FAR_US).view()), SamplesPacker::AddResult::OK);
        ASSERT_EQ(m_packer.add(makeSample(0, 1, FAR_US).view()), SamplesPacker::AddResult::OK);
        const telemetry_Samples &record = m_packer.finish(0);
        EXPECT_EQ(record.first_time_us, -FAR_US);
        const std::array<std::uint8_t, 1> channels{1};
        const auto rows = readAll(record, channels);
        ASSERT_EQ(rows.size(), 2U);
        EXPECT_EQ(rows.at(0).timeUs, -FAR_US);
        EXPECT_EQ(rows.at(1).timeUs, FAR_US);
    }

    TEST_F(TelemetrySamplesPackerTest, TheHeaderCarriesStartConfigAndLost)
    {
        m_packer.begin(START, CONFIG);
        EXPECT_TRUE(m_packer.empty());
        ASSERT_EQ(m_packer.add(makeSample(0, 1, FIRST_TIME_US).view()),
                  SamplesPacker::AddResult::OK);
        EXPECT_FALSE(m_packer.empty());
        EXPECT_EQ(m_packer.samples(), 1U);
        const telemetry_Samples &record = m_packer.finish(LOST);
        EXPECT_EQ(record.start, START);
        EXPECT_EQ(record.config, CONFIG);
        EXPECT_EQ(record.lost, LOST);
        EXPECT_EQ(record.first_time_us, FIRST_TIME_US);
    }

    TEST_F(TelemetrySamplesPackerTest, BeginEmptiesTheRecord)
    {
        m_packer.begin(1, 1);
        ASSERT_EQ(m_packer.add(makeSample(0, 1, 100).view()), SamplesPacker::AddResult::OK);
        m_packer.begin(2, 1);
        EXPECT_TRUE(m_packer.empty());
        EXPECT_EQ(m_packer.samples(), 0U);
        EXPECT_EQ(m_packer.finish(0).rows.size, 0U);
    }

    TEST_F(TelemetrySamplesPackerTest, ARowThatDoesNotFitIsSplit)
    {
        const Cursor cursor = fillFirstRecord();
        EXPECT_EQ(cursor.timeUs, THIRD_TIME_US);
        EXPECT_GT(cursor.group, 0);
        EXPECT_LT(cursor.group, SPLIT_CHANNELS.size());

        const telemetry_Samples &first = m_packer.finish(0);
        EXPECT_GE(first.rows.size, MIN_FULL_ROWS_SIZE);
        EXPECT_LE(first.rows.size, ROWS_SIZE);
        const auto rows = readAll(first, SPLIT_CHANNELS);
        ASSERT_EQ(rows.size(), 3U);
        EXPECT_EQ(rows.at(2).timeUs, THIRD_TIME_US);
    }

    TEST_F(TelemetrySamplesPackerTest, TheSplitRowContinuesInTheNextRecord)
    {
        Cursor cursor = fillFirstRecord();
        const auto firstRows = readAll(m_packer.finish(0), SPLIT_CHANNELS);
        ASSERT_EQ(firstRows.size(), 3U);

        // The caller sends the record, begins one and adds the sample again.
        m_packer.begin(1, 1);
        EXPECT_TRUE(addRestOfThirdTime(cursor));
        const telemetry_Samples &second = m_packer.finish(0);
        EXPECT_EQ(second.first_time_us, THIRD_TIME_US);
        const auto secondRows = readAll(second, SPLIT_CHANNELS);
        ASSERT_EQ(secondRows.size(), 1U);
        EXPECT_EQ(secondRows.at(0).timeUs, THIRD_TIME_US);
        EXPECT_EQ(firstRows.at(2).mask & secondRows.at(0).mask, 0U);
        EXPECT_EQ(firstRows.at(2).mask | secondRows.at(0).mask, ALL_SPLIT_GROUPS);
    }

    TEST_F(TelemetrySamplesPackerTest, AFullAnswerLeavesTheRecordAsItWas)
    {
        m_packer.begin(1, 1);
        std::int64_t timeUs = STEP_US;
        std::uint8_t group = 0;
        while (m_packer.add(makeSample(group, FILL_CHANNELS, timeUs).view()) ==
               SamplesPacker::AddResult::OK)
        {
            if (++group == FEW_GROUPS)
            {
                group = 0;
                timeUs += STEP_US;
            }
        }
        const std::uint32_t samples = m_packer.samples();
        // Asking again changes nothing.
        EXPECT_EQ(m_packer.add(makeSample(group, FILL_CHANNELS, timeUs).view()),
                  SamplesPacker::AddResult::FULL);
        EXPECT_EQ(m_packer.samples(), samples);
    }

    TEST_F(TelemetrySamplesPackerTest, ARecordFullStaysEncodable)
    {
        m_packer.begin(UINT32_MAX, UINT32_MAX);
        std::uint8_t group = 0;
        std::int64_t timeUs = -FAR_US;
        while (m_packer.add(makeSample(group, FILL_CHANNELS, timeUs, LOW_COUNT).view()) ==
               SamplesPacker::AddResult::OK)
        {
            group = static_cast<std::uint8_t>((group + 1) % MAX_GROUPS);
            if (group == 0)
            {
                timeUs += BIG_STEP_US;
            }
        }
        const telemetry_Samples &record = m_packer.finish(UINT32_MAX);
        std::size_t size = 0;
        ASSERT_TRUE(pb_get_encoded_size(&size, telemetry_Samples_fields, &record));
        EXPECT_LE(size, datalink::RELIABLE_PAYLOAD_SIZE);
    }

    TEST_F(TelemetrySamplesPackerTest, TheWidestSampleFitsAnEmptyRecord)
    {
        m_packer.begin(UINT32_MAX, UINT32_MAX);
        const OwnedSample widest = makeSample(LAST_GROUP, MAX_CHANNELS, -FAR_US, LOW_COUNT);

        ASSERT_EQ(m_packer.add(widest.view()), SamplesPacker::AddResult::OK);

        const telemetry_Samples &record = m_packer.finish(UINT32_MAX);
        EXPECT_EQ(record.rows.size, WIDEST_ROW_SIZE);
        std::array<std::uint8_t, MAX_GROUPS> channels{};
        channels.at(LAST_GROUP) = MAX_CHANNELS;
        const auto rows = readAll(record, channels);
        ASSERT_EQ(rows.size(), 1U);
        EXPECT_EQ(countsOf(rows.front(), LAST_GROUP), widest.counts);
        std::size_t size = 0;
        ASSERT_TRUE(pb_get_encoded_size(&size, telemetry_Samples_fields, &record));
        EXPECT_LE(size, datalink::RELIABLE_PAYLOAD_SIZE);
    }

    TEST_F(TelemetrySamplesPackerTest, AWideAndASmallSampleTakeTwoRecords)
    {
        const OwnedSample wide = makeSample(LAST_GROUP, MAX_CHANNELS, -FAR_US, LOW_COUNT);
        const OwnedSample small = makeSample(0, 3, -FAR_US, BASE_A);
        m_packer.begin(1, 1);
        ASSERT_EQ(m_packer.add(wide.view()), SamplesPacker::AddResult::OK);

        ASSERT_EQ(m_packer.add(small.view()), SamplesPacker::AddResult::FULL);

        static_cast<void>(m_packer.finish(0));
        m_packer.begin(1, 1);
        ASSERT_EQ(m_packer.add(small.view()), SamplesPacker::AddResult::OK);
        const std::array<std::uint8_t, 1> channels{3};
        const auto rows = readAll(m_packer.finish(0), channels);
        ASSERT_EQ(rows.size(), 1U);
        EXPECT_EQ(rows.front().timeUs, -FAR_US);
        EXPECT_EQ(countsOf(rows.front(), 0), small.counts);
    }

    TEST(TelemetrySamplesReaderTest, ATruncatedRecordIsReported)
    {
        SamplesPacker packer;
        packer.begin(1, 1);
        ASSERT_EQ(packer.add(makeSample(0, 3, STEP_US).view()), SamplesPacker::AddResult::OK);
        telemetry_Samples record = packer.finish(0);
        --record.rows.size;
        const std::array<std::uint8_t, 1> channels{3};
        SamplesReader reader{record, channels};
        DecodedRow row;
        EXPECT_EQ(reader.next(row), SamplesReader::ReadResult::TRUNCATED);
        EXPECT_EQ(reader.next(row), SamplesReader::ReadResult::END);
    }

    TEST(TelemetrySamplesReaderTest, AnUnknownGroupIsReported)
    {
        SamplesPacker packer;
        packer.begin(1, 1);
        ASSERT_EQ(packer.add(makeSample(1, 3, STEP_US).view()), SamplesPacker::AddResult::OK);
        const telemetry_Samples &record = packer.finish(0);
        const std::array<std::uint8_t, 2> channels{3, 0};
        SamplesReader reader{record, channels};
        DecodedRow row;
        EXPECT_EQ(reader.next(row), SamplesReader::ReadResult::UNKNOWN_GROUP);
    }

    TEST(TelemetrySamplesReaderTest, AnEmptyRecordHasNoRow)
    {
        SamplesPacker packer;
        packer.begin(1, 1);
        const std::array<std::uint8_t, 1> channels{3};
        SamplesReader reader{packer.finish(0), channels};
        DecodedRow row;
        EXPECT_EQ(reader.next(row), SamplesReader::ReadResult::END);
    }

} // namespace
} // namespace quadrille::telemetry
