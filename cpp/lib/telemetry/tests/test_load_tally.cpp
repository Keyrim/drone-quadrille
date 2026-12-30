#include "load_groups.hpp"
#include "load_tally.hpp"

#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the times and
    // the counts of the cases are the data of the tests

    /** @brief A tally, with the writer of a start whose group 1 is load.b */
    class LoadTallyTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            StartInfo start;
            start.groups.resize(2);
            start.groups.at(0).path = "check.fast";
            start.groups.at(1).path = "load.b";
            ASSERT_EQ(m_writer->open(start), AbsTelemetryWriter::WriteResult::OK);
        }

        /** @brief Write a row of load.b at a millisecond */
        void write(std::int64_t ms, std::uint32_t config = 1, std::uint32_t lost = 0)
        {
            GroundRow row{.timeUs = ms * 1000, .config = config, .lost = lost, .samples = {}};
            for (std::size_t channel = 0; channel < LoadGroups::CHANNELS; ++channel)
            {
                row.samples[1].push_back(loadCount(1, channel, row.timeUs));
            }
            write(row);
        }

        void write(const GroundRow &row)
        {
            EXPECT_EQ(m_writer->write(row), AbsTelemetryWriter::WriteResult::OK);
        }

        LoadTally m_tally;
        std::unique_ptr<AbsTelemetryWriter> m_writer{m_tally.make()};
    };

    TEST_F(LoadTallyTest, CountsTheBytesOfTheLoadAlone)
    {
        GroundRow other{.timeUs = 0, .config = 1, .lost = 0, .samples = {}};
        other.samples[0] = {1, 2, 3};
        write(other);
        write(5);
        write(6);

        const LoadTally::Report report = m_tally.report();
        EXPECT_EQ(report.samples, 2U);
        EXPECT_EQ(report.countBytes, 2U * LoadGroups::CHANNELS * sizeof(std::int16_t));
        EXPECT_EQ(report.wrongValues, 0U);
        EXPECT_EQ(report.missing, 0U);
    }

    TEST_F(LoadTallyTest, CountsWhatIsMissingInOneConfiguration)
    {
        write(5);
        write(9, 1, 2);
        write(100, 2); // the group was off between the two configurations

        EXPECT_EQ(m_tally.report().missing, 3U);
        EXPECT_EQ(m_tally.report().lost, 2U);
    }

    TEST_F(LoadTallyTest, SeesAValueOfAnotherMillisecondOrChannel)
    {
        GroundRow row{.timeUs = 7000, .config = 1, .lost = 0, .samples = {}};
        row.samples[1] = {loadCount(1, 0, 8000), loadCount(1, 1, 7000), loadCount(1, 3, 7000)};
        write(row);

        EXPECT_EQ(m_tally.report().wrongValues, 2U);
    }

    TEST_F(LoadTallyTest, TellsTheGroupsOn)
    {
        m_writer->onConfig(1, std::array<std::uint16_t, 2>{1000, 1000});
        EXPECT_EQ(m_tally.report().groupsOn, 1U);

        m_writer->onConfig(2, std::array<std::uint16_t, 2>{1000, 0});
        EXPECT_EQ(m_tally.report().groupsOn, 0U);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
