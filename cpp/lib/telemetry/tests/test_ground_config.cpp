#include "datalink_fixture.hpp"
#include "multi_drone_fixture.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/take_result.hpp"
#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/constants/telemetry_timings.hpp"
#include "telemetry/linux/config_parts.hpp"
#include "telemetry/linux/ground_config.hpp"
#include "telemetry/linux/telemetry_config_file.hpp"
#include "telemetry/linux/telemetry_config_store.hpp"
#include "telemetry/linux/telemetry_yaml.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the counts
    // and the times of the cases are the data of the tests

    using datalink::MultiDroneFixture;
    using SetResult = TelemetryConfigStore::SetResult;

    constexpr std::size_t SLOTS = 8;
    constexpr std::size_t DRONES = MultiDroneFixture::DRONES;
    constexpr std::chrono::seconds WAIT_AT_MOST{2};
    constexpr std::chrono::milliseconds WAIT_STEP{10};

    /** @brief The text of the example of the spec */
    constexpr std::string_view EXAMPLE =
        "# The rates of telemetry, in Hz, per node of the tree; 0 is off.\n"
        "# A node absent follows its parent.\n"
        "root: 0\n"
        "imu: 250\n"
        "imu.accel: 0\n"
        "baro: 50\n";

    /** @brief Make a configuration of entries `g0`, `g1`... at 1 Hz, 2 Hz... */
    GroundConfig makeConfig(std::size_t count)
    {
        GroundConfig config;
        for (std::size_t i = 0; i < count; ++i)
        {
            config.entries.push_back(
                {.path = "g" + std::to_string(i), .hz = static_cast<std::uint16_t>(i + 1)});
        }
        return config;
    }

    /** @brief The entries a part holds */
    std::span<const telemetry_ConfigEntry> entriesOf(const telemetry_Config &part)
    {
        return std::span{part.entries}.first(part.entries_count);
    }

    /** @brief Parse a text, the expected result in hand */
    YamlResult parse(std::string_view text, GroundConfig &config)
    {
        std::string error;
        const YamlResult result = parseTelemetryYaml(text, config, error);
        if (result != YamlResult::OK)
        {
            EXPECT_FALSE(error.empty()) << "a refusal says what and where";
        }
        return result;
    }

    TEST(GroundConfigYaml, TheExampleOfTheSpecParses)
    {
        GroundConfig config;

        ASSERT_EQ(parse(EXAMPLE, config), YamlResult::OK);

        ASSERT_EQ(config.entries.size(), 4U);
        EXPECT_EQ(config.entries.at(0).path, "root");
        EXPECT_EQ(config.entries.at(0).hz, 0);
        EXPECT_EQ(config.entries.at(1).path, "imu");
        EXPECT_EQ(config.entries.at(1).hz, 250);
        EXPECT_EQ(config.entries.at(2).path, "imu.accel");
        EXPECT_EQ(config.entries.at(2).hz, 0);
        EXPECT_EQ(config.entries.at(3).path, "baro");
        EXPECT_EQ(config.entries.at(3).hz, 50);
    }

    TEST(GroundConfigYaml, AnEmptyFileIsNoEntry)
    {
        for (const std::string_view text : {"", "# nothing but a comment\n", "\n\n"})
        {
            GroundConfig config{.entries = {{.path = "old", .hz = 1}}};

            EXPECT_EQ(parse(text, config), YamlResult::OK) << text;
            EXPECT_TRUE(config.entries.empty()) << text;
        }
    }

    TEST(GroundConfigYaml, BrokenYamlIsRefused)
    {
        GroundConfig config;

        EXPECT_EQ(parse("imu: [1", config), YamlResult::NOT_YAML);
    }

    TEST(GroundConfigYaml, AListIsRefused)
    {
        GroundConfig config;

        EXPECT_EQ(parse("- imu", config), YamlResult::NOT_A_MAP);
        EXPECT_EQ(parse("imu", config), YamlResult::NOT_A_MAP);
    }

    TEST(GroundConfigYaml, BadPathsAreRefused)
    {
        const std::string tooLong = std::string(PATH_SIZE + 1, 'a') + ": 1";
        for (const std::string &text : {std::string{"Imu: 1"},
                                        std::string{"imu..gyro: 1"},
                                        std::string{"\"a b\": 1"},
                                        std::string{".imu: 1"},
                                        std::string{"? [a, b]\n: 1"},
                                        tooLong})
        {
            GroundConfig config;

            EXPECT_EQ(parse(text, config), YamlResult::BAD_PATH) << text;
        }
    }

    TEST(GroundConfigYaml, APathOfTheLongestSizeIsKept)
    {
        GroundConfig config;

        EXPECT_EQ(parse(std::string(PATH_SIZE, 'a') + ": 1", config), YamlResult::OK);
    }

    TEST(GroundConfigYaml, BadRatesAreRefused)
    {
        for (const std::string_view text : {"imu: -1",
                                            "imu: 2.5",
                                            "imu: abc",
                                            "imu: 65536",
                                            "imu: 99999999999999999999",
                                            "imu:",
                                            "imu: [1]",
                                            "imu: +5",
                                            "imu: 1e3"})
        {
            GroundConfig config;

            EXPECT_EQ(parse(text, config), YamlResult::BAD_RATE) << text;
        }
    }

    TEST(GroundConfigYaml, TheRatesOfTheEdgesAreKept)
    {
        GroundConfig config;

        ASSERT_EQ(parse("a: 0\nb: 65535\n", config), YamlResult::OK);
        EXPECT_EQ(config.entries.at(0).hz, 0);
        EXPECT_EQ(config.entries.at(1).hz, MAX_RATE_HZ);
    }

    TEST(GroundConfigYaml, TooManyEntriesAreRefused)
    {
        std::string text;
        for (std::size_t i = 0; i < MAX_CONFIG_ENTRIES; ++i)
        {
            text += "g" + std::to_string(i) + ": 1\n";
        }
        GroundConfig config;
        ASSERT_EQ(parse(text, config), YamlResult::OK);
        EXPECT_EQ(config.entries.size(), MAX_CONFIG_ENTRIES);

        text += "one-more: 1\n";
        EXPECT_EQ(parse(text, config), YamlResult::TOO_MANY);
    }

    TEST(GroundConfigYaml, APathTwiceIsRefused)
    {
        GroundConfig config;

        EXPECT_EQ(parse("imu: 1\nbaro: 2\nimu: 3\n", config), YamlResult::TWICE);
    }

    TEST(GroundConfigYaml, ARefusedTextLeavesTheConfigAsItWas)
    {
        GroundConfig config{.entries = {{.path = "old", .hz = 7}}};

        EXPECT_EQ(parse("imu: 1\nbaro: abc\n", config), YamlResult::BAD_RATE);

        ASSERT_EQ(config.entries.size(), 1U);
        EXPECT_EQ(config.entries.at(0).path, "old");
    }

    TEST(GroundConfigParts, AConfigIsSplitInParts)
    {
        const std::vector<telemetry_Config> parts = splitConfig(makeConfig(11), 4);

        ASSERT_EQ(parts.size(), 3U);
        const std::array<std::size_t, 3> sizes{5, 5, 1};
        std::size_t entry = 0;
        for (std::size_t i = 0; i < parts.size(); ++i)
        {
            EXPECT_EQ(parts.at(i).number, 4U);
            EXPECT_EQ(parts.at(i).part, i);
            EXPECT_EQ(parts.at(i).parts, 3U);
            ASSERT_EQ(parts.at(i).entries_count, sizes.at(i));
            for (std::size_t j = 0; j < sizes.at(i); ++j, ++entry)
            {
                EXPECT_EQ(std::string{entriesOf(parts.at(i))[j].path}, "g" + std::to_string(entry));
                EXPECT_EQ(entriesOf(parts.at(i))[j].rate_hz, entry + 1);
            }
        }
    }

    TEST(GroundConfigParts, AConfigOfWholePartsHasNoEmptyOne)
    {
        EXPECT_EQ(splitConfig(makeConfig(CONFIG_ENTRIES_PER_PART), 1).size(), 1U);
        EXPECT_EQ(splitConfig(makeConfig(2 * CONFIG_ENTRIES_PER_PART), 1).size(), 2U);
    }

    TEST(GroundConfigParts, NoEntryIsOneEmptyPart)
    {
        const std::vector<telemetry_Config> parts = splitConfig(GroundConfig{}, 9);

        ASSERT_EQ(parts.size(), 1U);
        EXPECT_EQ(parts.at(0).number, 9U);
        EXPECT_EQ(parts.at(0).part, 0U);
        EXPECT_EQ(parts.at(0).parts, 1U);
        EXPECT_EQ(parts.at(0).entries_count, 0U);
    }

    /** @brief Keeps the parts of configuration a drone takes */
    class DroneConfigs
    {
      public:
        DroneConfigs(datalink::DatalinkManager &manager,
                     std::span<datalink::ReliableReceiveState> streams)
            : receiver(
                  manager.receiveReliable<telemetry_Config, &DroneConfigs::onPart>(*this, streams))
        {
        }

        /** @brief Get the numbers of the configurations taken, once each, in order */
        [[nodiscard]] std::vector<std::uint32_t> numbers() const
        {
            std::vector<std::uint32_t> result;
            for (const telemetry_Config &part : parts)
            {
                if (result.empty() || result.back() != part.number)
                {
                    result.push_back(part.number);
                }
            }
            return result;
        }

        std::vector<telemetry_Config> parts; ///< The parts taken, in order

      private:
        datalink::TakeResult onPart(datalink::NodeId /*source*/, const telemetry_Config &part)
        {
            parts.push_back(part);
            return datalink::TakeResult::OK;
        }

      public:
        datalink::ReliableReceiver receiver; ///< The receiver of the Config
    };

    /** @brief Three drones that take the configuration, and a store on the ground */
    class GroundConfigStoreTest : public MultiDroneFixture
    {
      protected:
        /** @brief Get the paths of the entries of the parts of a drone, in order */
        static std::vector<std::string> pathsOf(const DroneConfigs &drone)
        {
            std::vector<std::string> paths;
            for (const telemetry_Config &part : drone.parts)
            {
                for (std::size_t i = 0; i < part.entries_count; ++i)
                {
                    paths.emplace_back(entriesOf(part)[i].path);
                }
            }
            return paths;
        }

        std::array<datalink::ReliableReceiverBuffers<NODES>, DRONES> m_receiverBuffers;
        DroneConfigs m_first{drone(0).manager, m_receiverBuffers.at(0).streams()};
        DroneConfigs m_second{drone(1).manager, m_receiverBuffers.at(1).streams()};
        DroneConfigs m_third{drone(2).manager, m_receiverBuffers.at(2).streams()};
        datalink::ReliableSenderBuffers<DRONES, SLOTS> m_senderBuffers;
        TelemetryConfigStore m_store{m_ground.manager, m_ground.diag, m_senderBuffers.storage()};
    };

    TEST_F(GroundConfigStoreTest, ASetReachesEveryDrone)
    {
        advance(datalink::ANNOUNCE_PERIOD);

        ASSERT_EQ(m_store.set(makeConfig(7)), SetResult::OK);
        advance(datalink::RELIABLE_RETRY);

        for (const DroneConfigs *drone : {&m_first, &m_second, &m_third})
        {
            ASSERT_EQ(drone->parts.size(), 2U);
            EXPECT_EQ(drone->parts.at(0).part, 0U);
            EXPECT_EQ(drone->parts.at(1).part, 1U);
            EXPECT_EQ(drone->numbers(), std::vector<std::uint32_t>{1});
            EXPECT_EQ(pathsOf(*drone).size(), 7U);
        }
        EXPECT_EQ(m_store.current().entries.size(), 7U);
    }

    TEST_F(GroundConfigStoreTest, ADroneThatAppearsGetsTheCurrent)
    {
        cut(2, true);
        advance(datalink::ANNOUNCE_PERIOD);
        ASSERT_EQ(m_store.set(makeConfig(3)), SetResult::OK);
        advance(datalink::RELIABLE_RETRY);
        EXPECT_EQ(m_first.parts.size(), 1U);
        EXPECT_TRUE(m_third.parts.empty());

        cut(2, false);
        advance(2 * datalink::ANNOUNCE_PERIOD + datalink::RELIABLE_RETRY);

        ASSERT_EQ(m_third.parts.size(), 1U);
        EXPECT_EQ(m_third.parts.at(0).number, 1U);
        EXPECT_EQ(m_third.parts.at(0).entries_count, 3U);
        // The others were not sent it again.
        EXPECT_EQ(m_first.parts.size(), 1U);
        EXPECT_EQ(m_second.parts.size(), 1U);
    }

    TEST_F(GroundConfigStoreTest, NothingIsSentToADroneBeforeAnySet)
    {
        advance(datalink::ANNOUNCE_PERIOD + datalink::RELIABLE_RETRY);

        EXPECT_TRUE(m_first.parts.empty());
        EXPECT_TRUE(m_second.parts.empty());
        EXPECT_TRUE(m_third.parts.empty());
    }

    TEST_F(GroundConfigStoreTest, ARefusedSetSendsNothing)
    {
        advance(datalink::ANNOUNCE_PERIOD);
        ASSERT_EQ(m_store.set(makeConfig(2)), SetResult::OK);
        advance(datalink::RELIABLE_RETRY);
        ASSERT_EQ(m_first.parts.size(), 1U);

        GroundConfig badPath = makeConfig(2);
        badPath.entries.push_back({.path = "Imu", .hz = 1});
        GroundConfig twice = makeConfig(2);
        twice.entries.push_back({.path = "g0", .hz = 9});

        EXPECT_EQ(m_store.set(badPath), SetResult::BAD_PATH);
        EXPECT_EQ(m_store.set(makeConfig(MAX_CONFIG_ENTRIES + 1)), SetResult::TOO_MANY);
        EXPECT_EQ(m_store.set(twice), SetResult::TWICE);
        advance(datalink::RELIABLE_RETRY);

        for (const DroneConfigs *drone : {&m_first, &m_second, &m_third})
        {
            EXPECT_EQ(drone->parts.size(), 1U);
        }
        EXPECT_EQ(m_store.current().entries.size(), 2U);
    }

    TEST_F(GroundConfigStoreTest, AnEntryWithoutAValidPathIsRefusedAtTheStore)
    {
        EXPECT_EQ(m_store.set({.entries = {{.path = "", .hz = 1}}}), SetResult::BAD_PATH);
        EXPECT_EQ(m_store.set({.entries = {{.path = "a b", .hz = 1}}}), SetResult::BAD_PATH);
        EXPECT_TRUE(m_store.current().entries.empty());
    }

    TEST_F(GroundConfigStoreTest, TheNumbersGoUpByOne)
    {
        advance(datalink::ANNOUNCE_PERIOD);

        ASSERT_EQ(m_store.set(makeConfig(1)), SetResult::OK);
        EXPECT_EQ(m_store.set(makeConfig(MAX_CONFIG_ENTRIES + 1)), SetResult::TOO_MANY);
        ASSERT_EQ(m_store.set(makeConfig(2)), SetResult::OK);
        ASSERT_EQ(m_store.set(GroundConfig{}), SetResult::OK);
        advance(datalink::RELIABLE_RETRY);

        const std::vector<std::uint32_t> expected{1, 2, 3};
        EXPECT_EQ(m_first.numbers(), expected);
        EXPECT_EQ(m_second.numbers(), expected);
        EXPECT_EQ(m_third.numbers(), expected);
        // An empty configuration is one empty part.
        EXPECT_EQ(m_first.parts.back().parts, 1U);
        EXPECT_EQ(m_first.parts.back().entries_count, 0U);
    }

    /** @brief A folder under the temporary directory, removed with the test */
    class GroundConfigFileTest : public datalink::DatalinkFixture
    {
      protected:
        void SetUp() override
        {
            datalink::DatalinkFixture::SetUp();
            if (HasFatalFailure())
            {
                return;
            }
            ASSERT_TRUE(std::filesystem::create_directories(m_folder));
        }

        void TearDown() override
        {
            std::error_code ignored;
            std::filesystem::remove_all(m_folder, ignored);
        }

        /** @brief Write the file, and move its time of modification: a save is taken at once, as
         *         the clock of the files may not move between two quick saves */
        void save(std::string_view text)
        {
            {
                std::ofstream file{m_path, std::ios::trunc};
                file << text;
            }
            m_saves += std::chrono::seconds{1};
            std::filesystem::last_write_time(m_path, m_saves);
        }

        /** @brief Wait for a condition, at most WAIT_AT_MOST */
        static bool waitFor(const std::function<bool()> &condition)
        {
            const auto end = std::chrono::steady_clock::now() + WAIT_AT_MOST;
            while (!condition())
            {
                if (std::chrono::steady_clock::now() > end)
                {
                    return false;
                }
                std::this_thread::sleep_for(WAIT_STEP);
            }
            return true;
        }

        /** @brief Count the lines logged that hold a text; the file must be stopped */
        [[nodiscard]] std::size_t logged(std::string_view text) const
        {
            return static_cast<std::size_t>(
                std::ranges::count_if(m_ground.sink.lines, [text](const std::string &line) {
                    return line.find(text) != std::string::npos;
                }));
        }

        /** @brief Get a folder of its own under the temporary directory; not made yet */
        static std::filesystem::path uniqueFolder()
        {
            return std::filesystem::temp_directory_path() /
                   ("telemetry-ground-config-" +
                    std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        }

        std::filesystem::path m_folder{uniqueFolder()};
        std::filesystem::path m_path{m_folder / "telemetry.yaml"};
        std::filesystem::file_time_type m_saves{std::filesystem::file_time_type::clock::now()};
        datalink::ReliableSenderBuffers<1, SLOTS> m_senderBuffers;
        TelemetryConfigStore m_store{m_ground.manager, m_ground.diag, m_senderBuffers.storage()};
        TelemetryConfigFile m_file{m_ground.diag, m_store, m_path};
    };

    TEST_F(GroundConfigFileTest, TheFileIsReadAtStart)
    {
        save(EXAMPLE);

        m_file.start();

        // Read before start() returns: no wait.
        EXPECT_EQ(m_store.current().entries.size(), 4U);
        EXPECT_EQ(m_store.current().entries.at(1).path, "imu");
    }

    TEST_F(GroundConfigFileTest, ASaveIsTakenWithinASecond)
    {
        save("imu: 10\n");
        m_file.start();
        ASSERT_EQ(m_store.current().entries.size(), 1U);

        save("imu: 10\nbaro: 20\n");

        EXPECT_TRUE(waitFor([this] { return m_store.current().entries.size() == 2; }));
        m_file.stop();
        EXPECT_EQ(m_store.current().entries.at(1).path, "baro");
        EXPECT_EQ(m_store.current().entries.at(1).hz, 20);
    }

    TEST_F(GroundConfigFileTest, ABrokenSaveKeepsTheConfig)
    {
        save("imu: 10\n");
        m_file.start();
        ASSERT_EQ(m_store.current().entries.size(), 1U);

        save("imu: [1\n");
        std::this_thread::sleep_for(2 * CONFIG_POLL_PERIOD);
        save("imu: 99999\n");
        std::this_thread::sleep_for(2 * CONFIG_POLL_PERIOD);
        m_file.stop();

        ASSERT_EQ(m_store.current().entries.size(), 1U);
        EXPECT_EQ(m_store.current().entries.at(0).hz, 10);
        // At least once each: a poll between the write and the move of the time reads a save twice.
        EXPECT_GE(logged("refused"), 2U);
    }

    TEST_F(GroundConfigFileTest, AMissingFileIsEverythingOff)
    {
        ASSERT_EQ(m_store.set(makeConfig(2)), SetResult::OK);

        m_file.start();
        std::this_thread::sleep_for(2 * CONFIG_POLL_PERIOD);
        m_file.stop();

        EXPECT_TRUE(m_store.current().entries.empty());
        // Logged once, not at each poll.
        EXPECT_EQ(logged("missing"), 1U);
    }

    TEST_F(GroundConfigFileTest, AFileThatAppearsIsTaken)
    {
        m_file.start();
        ASSERT_TRUE(m_store.current().entries.empty());

        save("baro: 5\n");

        EXPECT_TRUE(waitFor([this] { return m_store.current().entries.size() == 1; }));
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
