#include "capture_log_sink.hpp"

#include "datalink/types/node_id.hpp"
#include "diag/services/diag_manager.hpp"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/csv_telemetry_writer.hpp"
#include "telemetry/linux/csv_writer_factory.hpp"
#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"

#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <unistd.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <regex>
#include <string>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the times and
    // the values of the cases are the data of the tests

    using WriteResult = AbsTelemetryWriter::WriteResult;

    constexpr datalink::NodeId DRONE = 0xD1;
    constexpr std::uint32_t START = 0x2A;

    /** @brief The unit of the first group, in a start with two groups */
    StartInfo startInfo(const std::string &unit = "deg/s")
    {
        StartInfo start;
        start.drone = DRONE;
        start.start = START;
        start.groups.push_back(
            GroupInfo{.path = "imu.gyro",
                      .naturalHz = 1000,
                      .appliedHz = 250,
                      .channels = {{.name = "x", .unit = unit, .scale = 0.25F},
                                   {.name = "y", .unit = unit, .scale = 0.25F}}});
        start.groups.push_back(GroupInfo{.path = "baro",
                                         .naturalHz = 50,
                                         .appliedHz = 50,
                                         .channels = {{.name = "p", .unit = "Pa", .scale = 1.0F}}});
        return start;
    }

    class CsvTelemetryWriterTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            m_folder = std::filesystem::temp_directory_path() /
                       ("quadrille-csv-test-" + std::to_string(::getpid()) + "-" +
                        ::testing::UnitTest::GetInstance()->current_test_info()->name());
            std::filesystem::remove_all(m_folder);
            ASSERT_TRUE(m_diag.init());
        }

        void TearDown() override
        {
            std::filesystem::remove_all(m_folder);
        }

        /** @brief The text of a file */
        static std::string Read(const std::filesystem::path &path)
        {
            std::ifstream file{path};
            return {std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
        }

        /** @brief The cells of the channels of a row, in a start of one group of them */
        std::string cellsOf(const std::vector<ChannelInfo> &channels,
                            const std::vector<std::int16_t> &counts)
        {
            StartInfo start = startInfo();
            start.groups = {
                GroupInfo{.path = "g", .naturalHz = 50, .appliedHz = 50, .channels = channels}};
            CsvTelemetryWriter writer{m_diag, m_folder};
            EXPECT_EQ(writer.open(start), WriteResult::OK);
            GroundRow row;
            row.timeUs = 1;
            row.config = 1;
            row.samples[0] = counts;
            EXPECT_EQ(writer.write(row), WriteResult::OK);

            std::string text = Read(writer.path());
            const std::string before = "\n0.000001,1,,";
            const std::size_t first = text.find(before);
            if (first == std::string::npos)
            {
                return text;
            }
            const std::size_t cells = first + before.size();
            return text.substr(cells, text.size() - cells - 1);
        }

        std::filesystem::path m_folder;
        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        diag::CaptureLogSink m_log;
        diag::DiagManager m_diag{{.system = m_system, .logical = m_logical}, m_log};
    };

    TEST_F(CsvTelemetryWriterTest, TheHeaderNamesEveryChannel)
    {
        CsvTelemetryWriter writer{m_diag, m_folder};
        ASSERT_EQ(writer.open(startInfo()), WriteResult::OK);

        EXPECT_EQ(Read(writer.path()),
                  "time,config,lost,imu.gyro.x [deg/s],imu.gyro.y [deg/s],baro.p [Pa]\n");
        writer.close();
    }

    TEST_F(CsvTelemetryWriterTest, ARowIsWritten)
    {
        CsvTelemetryWriter writer{m_diag, m_folder};
        ASSERT_EQ(writer.open(startInfo()), WriteResult::OK);
        GroundRow row;
        row.timeUs = 12'004'000;
        row.config = 3;
        row.samples[0] = {5, -2, 0, 0, 0};

        ASSERT_EQ(writer.write(row), WriteResult::OK);

        // The group of baro is not in the row: its cell is empty. The file is flushed already.
        EXPECT_EQ(Read(writer.path()),
                  "time,config,lost,imu.gyro.x [deg/s],imu.gyro.y [deg/s],baro.p [Pa]\n"
                  "12.004000,3,,1.25,-0.50,\n");
        writer.close();
    }

    TEST_F(CsvTelemetryWriterTest, ACellIsTheOffsetPlusTheCountTimesTheScale)
    {
        const std::string cells =
            cellsOf({{.name = "p", .unit = "", .scale = 0.5F, .offset = 101325.0F},
                     {.name = "q", .unit = "", .scale = 0.5F, .offset = 101325.0F}},
                    {1, -2});

        EXPECT_EQ(cells, "101325.5,101324.0");
    }

    TEST_F(CsvTelemetryWriterTest, ACellHasTheDecimalsOfItsScale)
    {
        const std::string cells = cellsOf({{.name = "a", .unit = "", .scale = 1.0F},
                                           {.name = "b", .unit = "", .scale = 0.25F},
                                           {.name = "c", .unit = "", .scale = 0.01F},
                                           {.name = "d", .unit = "", .scale = 0.0011F},
                                           // No count of decimals up to 5 makes it whole: the most
                                           {.name = "e", .unit = "", .scale = 1e-7F}},
                                          {12, 1, -3, 2, 10});

        EXPECT_EQ(cells, "12,0.25,-0.03,0.0022,0.000001");
    }

    TEST_F(CsvTelemetryWriterTest, AValueThatRoundsToZeroHasNoSign)
    {
        const std::string cells =
            cellsOf({{.name = "a", .unit = "", .scale = 0.01F, .offset = -0.001F},
                     {.name = "b", .unit = "", .scale = 1.0F, .offset = -0.25F},
                     {.name = "c", .unit = "", .scale = 0.01F, .offset = -0.006F}},
                    {0, 0, 0});

        EXPECT_EQ(cells, "0.00,0,-0.01");
    }

    TEST_F(CsvTelemetryWriterTest, ASampleShortOfCountsLeavesItsLastCellsEmpty)
    {
        CsvTelemetryWriter writer{m_diag, m_folder};
        ASSERT_EQ(writer.open(startInfo()), WriteResult::OK);
        GroundRow row;
        row.timeUs = 1;
        row.config = 1;
        row.samples[0] = {5};

        ASSERT_EQ(writer.write(row), WriteResult::OK);

        EXPECT_NE(Read(writer.path()).find("0.000001,1,,1.25,,\n"), std::string::npos);
        writer.close();
    }

    TEST_F(CsvTelemetryWriterTest, TheLostCountIsWritten)
    {
        CsvTelemetryWriter writer{m_diag, m_folder};
        ASSERT_EQ(writer.open(startInfo()), WriteResult::OK);
        GroundRow row;
        row.timeUs = 1;
        row.config = 1;
        row.lost = 12;
        row.samples[1] = {100, 0, 0, 0, 0};

        ASSERT_EQ(writer.write(row), WriteResult::OK);

        EXPECT_NE(Read(writer.path()).find("0.000001,1,12,,,100\n"), std::string::npos);
        writer.close();
    }

    TEST_F(CsvTelemetryWriterTest, AGroupOfTheMostChannelsHasAColumnEach)
    {
        StartInfo start = startInfo();
        start.groups = {
            GroupInfo{.path = "wide", .naturalHz = 50, .appliedHz = 50, .channels = {}}};
        GroundRow row;
        row.timeUs = 1;
        row.config = 1;
        for (std::size_t channel = 0; channel < MAX_CHANNELS; ++channel)
        {
            start.groups.front().channels.push_back(
                {.name = "c" + std::to_string(channel), .unit = "u", .scale = 0.5F});
            row.samples[0].push_back(static_cast<std::int16_t>(channel));
        }
        CsvTelemetryWriter writer{m_diag, m_folder};
        ASSERT_EQ(writer.open(start), WriteResult::OK);

        ASSERT_EQ(writer.write(row), WriteResult::OK);

        const std::string text = Read(writer.path());
        const std::size_t end = text.find('\n');
        ASSERT_NE(end, std::string::npos);
        const std::string header = text.substr(0, end);
        const std::string line = text.substr(end + 1, text.size() - end - 2);
        // time, config, lost, then a cell per channel
        EXPECT_EQ(std::ranges::count(header, ',') + 1, 78);
        EXPECT_EQ(std::ranges::count(line, ',') + 1, 78);
        EXPECT_EQ(line.substr(line.rfind(',') + 1), "37.0");
        writer.close();
    }

    TEST_F(CsvTelemetryWriterTest, ATextWithACommaStaysOneColumn)
    {
        CsvTelemetryWriter writer{m_diag, m_folder};
        ASSERT_EQ(writer.open(startInfo("m,s")), WriteResult::OK);

        EXPECT_EQ(Read(writer.path()),
                  "time,config,lost,\"imu.gyro.x [m,s]\",\"imu.gyro.y [m,s]\",baro.p [Pa]\n");
        writer.close();
    }

    TEST_F(CsvTelemetryWriterTest, ANegativeTimeKeepsItsSign)
    {
        CsvTelemetryWriter writer{m_diag, m_folder};
        ASSERT_EQ(writer.open(startInfo()), WriteResult::OK);
        GroundRow row;
        row.timeUs = -1500;
        row.config = 1;
        row.samples[0] = {1, 1, 0, 0, 0};

        ASSERT_EQ(writer.write(row), WriteResult::OK);

        EXPECT_NE(Read(writer.path()).find("\n-0.001500,1,,"), std::string::npos);
        writer.close();
    }

    TEST_F(CsvTelemetryWriterTest, TheFileIsNamedByDroneAndStart)
    {
        CsvTelemetryWriter writer{m_diag, m_folder};
        ASSERT_EQ(writer.open(startInfo()), WriteResult::OK);

        EXPECT_EQ(writer.path().parent_path(), m_folder);
        const std::string name = writer.path().filename().string();
        EXPECT_TRUE(
            std::regex_match(name, std::regex{"telemetry-[0-9]+-00000000000000d1-0000002a\\.csv"}))
            << name;
        writer.close();
    }

    TEST_F(CsvTelemetryWriterTest, AFolderThatCannotBeMadeFailsTheOpening)
    {
        // A file where the folder should be
        std::filesystem::create_directories(m_folder);
        const std::filesystem::path blocker = m_folder / "blocker";
        std::ofstream{blocker} << "x";
        CsvTelemetryWriter writer{m_diag, blocker / "inside"};

        EXPECT_EQ(writer.open(startInfo()), WriteResult::FAILED);
    }

    TEST_F(CsvTelemetryWriterTest, AFailureToOpenLogsThePathAndTheReason)
    {
        std::filesystem::create_directories(m_folder);
        const std::filesystem::path blocker = m_folder / "blocker";
        std::ofstream{blocker} << "x";
        CsvTelemetryWriter writer{m_diag, blocker / "inside"};

        EXPECT_EQ(writer.open(startInfo()), WriteResult::FAILED);

        ASSERT_EQ(m_log.lines.size(), 1U);
        EXPECT_NE(m_log.lines.front().find((blocker / "inside").string()), std::string::npos)
            << m_log.lines.front();
        // The line is cut at the length of a log line: the reason starts where the path ends
        EXPECT_NE(m_log.lines.front().find("cannot be made: Not"), std::string::npos)
            << m_log.lines.front();
    }

    TEST_F(CsvTelemetryWriterTest, TheFactoryMakesAWriterOfItsFolder)
    {
        CsvWriterFactory factory{m_diag, m_folder};
        const std::unique_ptr<AbsTelemetryWriter> writer = factory.make();
        ASSERT_NE(writer, nullptr);

        EXPECT_EQ(writer->open(startInfo()), WriteResult::OK);
        writer->close();
        std::size_t files = 0;
        for (const auto &entry : std::filesystem::directory_iterator{m_folder})
        {
            EXPECT_TRUE(entry.is_regular_file());
            ++files;
        }
        EXPECT_EQ(files, 1U);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
