#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/services/samples_packer.hpp"
#include "telemetry/services/samples_reader.hpp"

#include <act_os/clock.hpp>

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the times
    // and the counts of the cases are the data of the tests

    using std::chrono::microseconds;
    using ReadResult = SamplesReader::ReadResult;

    /** @brief The channels of the groups of the tests; 31 is the last group */
    constexpr std::array<std::uint8_t, 32> CHANNELS = [] {
        std::array<std::uint8_t, 32> channels{};
        channels.at(0) = 3;
        channels.at(1) = 2;
        channels.at(2) = 72;
        channels.at(31) = MAX_CHANNELS;
        return channels;
    }();

    /** @brief A packer, its place, and what is read back */
    class SamplesPackerTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            m_packer.open(m_place, {.start = 7, .config = 3, .lost = 12});
        }

        /** @brief Add a sample whose counts are base, base + 1...; false when it does not fit */
        bool add(std::int64_t timeUs, std::uint8_t group, std::int16_t base = 0)
        {
            const std::size_t channels = CHANNELS.at(group);
            const std::span<std::byte> out =
                m_packer.add(act::os::Clock::time_point{microseconds{timeUs}}, group, channels);
            if (out.empty())
            {
                return false;
            }
            EXPECT_EQ(out.size(), channels * CHANNEL_COUNT_SIZE);
            for (std::size_t i = 0; i < channels; ++i)
            {
                const auto count = static_cast<std::int16_t>(base + static_cast<std::int16_t>(i));
                std::memcpy(out.subspan(i * CHANNEL_COUNT_SIZE).data(), &count, sizeof count);
            }
            return true;
        }

        /** @brief Close the block and read every row back; the last result must be END */
        std::vector<DecodedRow> close()
        {
            m_size = m_packer.close();
            SamplesReader reader{block(), CHANNELS};
            EXPECT_TRUE(reader.isValid());
            EXPECT_EQ(reader.header().start, 7U);
            EXPECT_EQ(reader.header().config, 3U);
            EXPECT_EQ(reader.header().lost, 12U);
            std::vector<DecodedRow> rows;
            DecodedRow row;
            ReadResult result = reader.next(row);
            while (result == ReadResult::OK)
            {
                rows.push_back(row);
                result = reader.next(row);
            }
            EXPECT_EQ(result, ReadResult::END);
            return rows;
        }

        [[nodiscard]] std::span<const std::uint8_t> block() const
        {
            return std::span{m_place}.first(m_size);
        }

        std::array<std::uint8_t, SAMPLE_BLOCK_SIZE> m_place{};
        SamplesPacker m_packer;
        std::size_t m_size{0};
    };

    std::vector<std::int16_t> countsOf(const DecodedRow &row, std::size_t group)
    {
        const std::span<const std::int16_t> counts = row.countsOf(group);
        return {counts.begin(), counts.end()};
    }

    TEST_F(SamplesPackerTest, SamplesOfOneTimeAreOneRow)
    {
        EXPECT_TRUE(add(4242, 1, -30000));
        EXPECT_TRUE(add(4242, 0, 10));

        const std::vector<DecodedRow> rows = close();

        ASSERT_EQ(rows.size(), 1U);
        EXPECT_EQ(rows[0].timeUs, 4242);
        EXPECT_EQ(rows[0].mask, 0b11U);
        EXPECT_EQ(countsOf(rows[0], 0), (std::vector<std::int16_t>{10, 11, 12}));
        EXPECT_EQ(countsOf(rows[0], 1), (std::vector<std::int16_t>{-30000, -29999}));
        EXPECT_TRUE(rows[0].countsOf(2).empty());
    }

    TEST_F(SamplesPackerTest, AnotherTimeStartsARowBeforeOrAfter)
    {
        EXPECT_TRUE(add(5000, 0));
        EXPECT_TRUE(add(3000, 0));
        EXPECT_TRUE(add(9'000'000'000'000'000, 0));

        const std::vector<DecodedRow> rows = close();

        ASSERT_EQ(rows.size(), 3U);
        EXPECT_EQ(rows[0].timeUs, 5000);
        EXPECT_EQ(rows[1].timeUs, 3000);
        EXPECT_EQ(rows[2].timeUs, 9'000'000'000'000'000);
    }

    TEST_F(SamplesPackerTest, AGroupTwiceAtOneTimeIsTwoRows)
    {
        EXPECT_TRUE(add(1000, 0, 1));
        EXPECT_TRUE(add(1000, 0, 5));

        const std::vector<DecodedRow> rows = close();

        ASSERT_EQ(rows.size(), 2U);
        EXPECT_EQ(rows[1].timeUs, 1000);
        EXPECT_EQ(rows[1].countsOf(0).front(), 5);
    }

    TEST_F(SamplesPackerTest, ATimeBeforeZeroIsRead)
    {
        EXPECT_TRUE(add(-5, 1));

        EXPECT_EQ(close().at(0).timeUs, -5);
    }

    TEST_F(SamplesPackerTest, TheBlockIsFullWhenASampleDoesNotFit)
    {
        std::int64_t samples = 0;
        while (add(samples * 1000, 2))
        {
            ++samples;
        }

        // Each of 72 channels: a byte, its time on two, and its counts.
        EXPECT_EQ(samples, 9);
        EXPECT_EQ(close().size(), 9U);
        EXPECT_GT(block().size() + 147, SAMPLE_BLOCK_SIZE);
        // A smaller one would have fitted: the packer keeps what it had.
        EXPECT_FALSE(m_packer.isOpen());
    }

    TEST_F(SamplesPackerTest, ASmallSampleFitsAfterAWideOneRefused)
    {
        while (add(0, 2))
        {
        }

        EXPECT_TRUE(add(0, 1, 4));

        EXPECT_EQ(countsOf(close().back(), 1), (std::vector<std::int16_t>{4, 5}));
    }

    TEST_F(SamplesPackerTest, TheWidestSampleFitsAfterTheLongestHeader)
    {
        constexpr std::uint32_t MOST = std::numeric_limits<std::uint32_t>::max();
        m_packer.open(m_place, {.start = MOST, .config = MOST, .lost = MOST});
        constexpr std::int64_t FAR_US = std::numeric_limits<std::int64_t>::min() / 1000;

        ASSERT_TRUE(add(FAR_US, 31));

        m_size = m_packer.close();
        SamplesReader reader{block(), CHANNELS};
        EXPECT_EQ(reader.header().lost, MOST);
        DecodedRow row;
        ASSERT_EQ(reader.next(row), ReadResult::OK);
        EXPECT_EQ(row.timeUs, FAR_US);
        EXPECT_EQ(row.countsOf(31).size(), MAX_CHANNELS);
    }

    TEST_F(SamplesPackerTest, ABlockWithNoSampleIsEmpty)
    {
        EXPECT_TRUE(m_packer.isOpen());
        EXPECT_EQ(m_packer.close(), 0U);
        EXPECT_FALSE(m_packer.isOpen());
    }

    TEST_F(SamplesPackerTest, ABlockCutIsMalformedAtEachByte)
    {
        EXPECT_TRUE(add(1000, 0));
        EXPECT_TRUE(add(3000, 0));
        const std::vector<DecodedRow> whole = close();
        ASSERT_EQ(whole.size(), 2U);
        const std::size_t firstRow = m_size - 9; // a byte, two of time, three counts

        for (std::size_t size = 0; size < m_size; ++size)
        {
            SamplesReader reader{block().first(size), CHANNELS};
            DecodedRow row;
            ReadResult result = reader.next(row);
            std::size_t rows = 0;
            while (result == ReadResult::OK)
            {
                ++rows;
                result = reader.next(row);
            }
            EXPECT_EQ(rows, size >= firstRow ? 1U : 0U) << size;
            // Cut between two samples, or before the first, it is a block that ends there.
            const bool isWhole = size == firstRow || size == firstRow - 7;
            EXPECT_EQ(result, isWhole ? ReadResult::END : ReadResult::MALFORMED) << size;
            EXPECT_EQ(reader.next(row), ReadResult::END) << size;
        }
    }

    TEST_F(SamplesPackerTest, ABlockOfAnotherFormatIsNotValid)
    {
        EXPECT_TRUE(add(1000, 0));
        m_size = m_packer.close();
        m_place.front() = SAMPLE_BLOCK_FORMAT + 1;

        SamplesReader reader{block(), CHANNELS};
        DecodedRow row;

        EXPECT_FALSE(reader.isValid());
        EXPECT_EQ(reader.header().start, 0U);
        EXPECT_EQ(reader.next(row), ReadResult::MALFORMED);
    }

    TEST_F(SamplesPackerTest, AGroupWithNoChannelsKnownStopsTheReading)
    {
        EXPECT_TRUE(add(1000, 0));
        EXPECT_TRUE(add(2000, 1));
        m_size = m_packer.close();

        constexpr std::array<std::uint8_t, 1> ONLY_THE_FIRST{3};
        SamplesReader reader{block(), ONLY_THE_FIRST};
        DecodedRow row;
        EXPECT_EQ(reader.next(row), ReadResult::OK);
        EXPECT_EQ(reader.next(row), ReadResult::UNKNOWN_GROUP);
        EXPECT_EQ(reader.next(row), ReadResult::END);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
