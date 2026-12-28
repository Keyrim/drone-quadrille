#include "datalink_fixture.hpp"
#include "multi_drone_fixture.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/types/take_result.hpp"
#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/constants/telemetry_timings.hpp"
#include "telemetry/linux/config_file_event.hpp"
#include "telemetry/linux/config_parts.hpp"
#include "telemetry/linux/config_store_event.hpp"
#include "telemetry/linux/ground_config.hpp"
#include "telemetry/linux/telemetry_config_file.hpp"
#include "telemetry/linux/telemetry_config_store.hpp"
#include "telemetry/linux/telemetry_yaml.hpp"

#include <act_ao/manual_active_object.hpp>
#include <act_os/clock.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <ios>
#include <iterator>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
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

    TEST(GroundConfigYaml, TheExampleFileParses)
    {
        std::ifstream file{QUADRILLE_TELEMETRY_EXAMPLE_YAML};
        ASSERT_TRUE(file.is_open()) << QUADRILLE_TELEMETRY_EXAMPLE_YAML;
        const std::string text{std::istreambuf_iterator<char>{file}, {}};
        GroundConfig config;

        ASSERT_EQ(parse(text, config), YamlResult::OK);

        const std::vector<std::pair<std::string, std::uint16_t>> expected{{"root", 0},
                                                                          {"imu", 250},
                                                                          {"baro", 50},
                                                                          {"rc", 50},
                                                                          {"power", 10},
                                                                          {"flight", 50},
                                                                          {"attitude", 50},
                                                                          {"sim", 50},
                                                                          {"datalink", 0}};
        ASSERT_EQ(config.entries.size(), expected.size());
        for (std::size_t i = 0; i < expected.size(); ++i)
        {
            EXPECT_EQ(config.entries.at(i).path, expected.at(i).first);
            EXPECT_EQ(config.entries.at(i).hz, expected.at(i).second) << expected.at(i).first;
        }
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

    /** @brief The path and the rate of each entry of a part */
    std::vector<std::pair<std::string, std::uint32_t>> entriesAsPairs(const telemetry_Config &part)
    {
        std::vector<std::pair<std::string, std::uint32_t>> pairs;
        for (const telemetry_ConfigEntry &entry : entriesOf(part))
        {
            pairs.emplace_back(entry.path, entry.rate_hz);
        }
        return pairs;
    }

    /** @brief Expect a part of makeConfig(): its place, and `count` entries from `first` */
    void expectPart(const telemetry_Config &part,
                    std::size_t index,
                    std::size_t first,
                    std::size_t count)
    {
        EXPECT_EQ(part.number, 4U);
        EXPECT_EQ(part.part, index);
        EXPECT_EQ(part.parts, 3U);
        std::vector<std::pair<std::string, std::uint32_t>> expected;
        for (std::size_t j = first; j < first + count; ++j)
        {
            expected.emplace_back("g" + std::to_string(j), j + 1);
        }
        EXPECT_EQ(entriesAsPairs(part), expected);
    }

    TEST(GroundConfigParts, AConfigIsSplitInParts)
    {
        const std::vector<telemetry_Config> parts = splitConfig(makeConfig(11), 4);

        ASSERT_EQ(parts.size(), 3U);
        expectPart(parts.at(0), 0, 0, 4);
        expectPart(parts.at(1), 1, 4, 4);
        expectPart(parts.at(2), 2, 8, 3);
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

    /** @brief Expect a drone to have taken makeConfig(7), the number 1, in two parts */
    void expectSevenInTwoParts(const DroneConfigs &drone)
    {
        ASSERT_EQ(drone.parts.size(), 2U);
        EXPECT_EQ(drone.parts.at(0).part, 0U);
        EXPECT_EQ(drone.parts.at(1).part, 1U);
        EXPECT_EQ(drone.numbers(), std::vector<std::uint32_t>{1});
        EXPECT_EQ(entriesOf(drone.parts.at(0)).size() + entriesOf(drone.parts.at(1)).size(), 7U);
    }

    /** @brief Three drones that take the configuration */
    class GroundConfigDrones : public MultiDroneFixture
    {
      protected:
        /** @brief Get the paths of the entries of the parts of a drone, in order */
        static std::vector<std::string> PathsOf(const DroneConfigs &drone)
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
    };

    /** @brief The drones, and a store on the ground that holds SLOTS records for each; the
     *         object of the store is not run unless a test runs it */
    class GroundConfigStoreTest : public GroundConfigDrones
    {
      protected:
        datalink::ReliableSenderBuffers<DRONES, SLOTS> m_senderBuffers;
        /** @brief The thread of the store; before the store, which posts to it */
        act::ao::ManualActiveObject<ConfigStoreEvent> m_storeEvents{
            TelemetryConfigStore::QUEUE_CAPACITY};
        TelemetryConfigStore m_store{
            m_clocks, m_ground.manager, m_ground.diag, m_storeEvents, m_senderBuffers.storage()};
    };

    /** @brief The drones, and a store whose drones hold a few records only; the object of the
     *         store is not run unless a test runs it */
    class GroundConfigFewSlotsTest : public GroundConfigDrones
    {
      protected:
        /** @brief Make the first drone full: it takes two parts of three, the third pending */
        void fillTheFirst()
        {
            advance(datalink::ANNOUNCE_PERIOD);
            // The drone takes nothing and acknowledges nothing, but is not yet lost.
            drone(0).link().setDown(true);
            ASSERT_EQ(m_store.set(makeConfig(11)), SetResult::OK); // 3 parts, 2 places
            drone(0).link().setDown(false);
            advance(datalink::RELIABLE_RETRY);
            ASSERT_EQ(m_first.parts.size(), 2U);
        }

        static constexpr std::size_t FEW_SLOTS = 2;
        datalink::ReliableSenderBuffers<DRONES, FEW_SLOTS> m_senderBuffers;
        /** @brief The thread of the store; before the store, which posts to it */
        act::ao::ManualActiveObject<ConfigStoreEvent> m_storeEvents{
            TelemetryConfigStore::QUEUE_CAPACITY};
        TelemetryConfigStore m_store{
            m_clocks, m_ground.manager, m_ground.diag, m_storeEvents, m_senderBuffers.storage()};
    };

    TEST_F(GroundConfigStoreTest, ASetReachesEveryDrone)
    {
        advance(datalink::ANNOUNCE_PERIOD);

        ASSERT_EQ(m_store.set(makeConfig(7)), SetResult::OK);
        advance(datalink::RELIABLE_RETRY);

        expectSevenInTwoParts(m_first);
        expectSevenInTwoParts(m_second);
        expectSevenInTwoParts(m_third);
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

        EXPECT_EQ(m_first.parts.size(), 1U);
        EXPECT_EQ(m_second.parts.size(), 1U);
        EXPECT_EQ(m_third.parts.size(), 1U);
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

    TEST_F(GroundConfigStoreTest, ALostDroneIsNotSentTo)
    {
        advance(datalink::ANNOUNCE_PERIOD);
        cut(2, true);
        advance(datalink::LOST_AFTER + datalink::ANNOUNCE_PERIOD);
        ASSERT_EQ(m_ground.manager.typeOf(MultiDroneFixture::THIRD_DRONE_ID),
                  datalink::NodeType::FLIGHT_CONTROLLER);

        ASSERT_EQ(m_store.set(makeConfig(3)), SetResult::OK);
        advance(datalink::RELIABLE_RETRY);
        EXPECT_EQ(m_first.parts.size(), 1U);
        EXPECT_TRUE(m_third.parts.empty());

        cut(2, false);
        advance(2 * datalink::ANNOUNCE_PERIOD + datalink::RELIABLE_RETRY);

        // Once, when it appears: nothing was held for it meanwhile.
        ASSERT_EQ(m_third.parts.size(), 1U);
        EXPECT_EQ(m_third.parts.at(0).number, 1U);
    }

    TEST_F(GroundConfigStoreTest, ADroneBackAfterManySavesGetsTheLatest)
    {
        advance(datalink::ANNOUNCE_PERIOD);
        cut(2, true);
        advance(datalink::LOST_AFTER + datalink::ANNOUNCE_PERIOD);

        // More parts than a drone has places: a drone sent to while lost would be full.
        for (std::size_t i = 1; i <= 3; ++i)
        {
            ASSERT_EQ(m_store.set(makeConfig(10 + i)), SetResult::OK);
            advance(datalink::RELIABLE_RETRY);
        }
        cut(2, false);
        advance(2 * datalink::ANNOUNCE_PERIOD + datalink::RELIABLE_RETRY);

        EXPECT_EQ(m_third.numbers(), std::vector<std::uint32_t>{3});
        EXPECT_EQ(PathsOf(m_third).size(), 13U);
        EXPECT_EQ(m_first.numbers(), (std::vector<std::uint32_t>{1, 2, 3}));
    }

    TEST_F(GroundConfigFewSlotsTest, AFullDroneIsRetried)
    {
        advance(datalink::ANNOUNCE_PERIOD);

        // The drone takes nothing and acknowledges nothing, but is not yet lost.
        drone(0).link().setDown(true);
        ASSERT_EQ(m_store.set(makeConfig(11)), SetResult::OK); // 3 parts, 2 places
        EXPECT_TRUE(m_first.parts.empty());
        drone(0).link().setDown(false);
        advance(datalink::RELIABLE_RETRY);
        EXPECT_EQ(m_first.parts.size(), 2U);

        // The places are free again: the third part goes at the retry, and only it.
        m_store.retryPending();
        advance(datalink::RELIABLE_RETRY);

        ASSERT_EQ(m_first.parts.size(), 3U);
        EXPECT_EQ(m_first.parts.at(2).part, 2U);
        EXPECT_EQ(m_first.numbers(), std::vector<std::uint32_t>{1});
        EXPECT_EQ(m_second.parts.size(), 3U);

        // Nothing is pending now.
        m_store.retryPending();
        advance(datalink::RELIABLE_RETRY);
        EXPECT_EQ(m_first.parts.size(), 3U);
    }

    TEST_F(GroundConfigFewSlotsTest, AFullDroneEndsOnTheCurrentConfig)
    {
        advance(datalink::ANNOUNCE_PERIOD);
        drone(0).link().setDown(true);
        ASSERT_EQ(m_store.set(makeConfig(11)), SetResult::OK);
        ASSERT_EQ(m_store.set(makeConfig(4)), SetResult::OK);
        drone(0).link().setDown(false);
        advance(datalink::RELIABLE_RETRY);
        m_store.retryPending();
        advance(datalink::RELIABLE_RETRY);
        m_store.retryPending();
        advance(datalink::RELIABLE_RETRY);

        // Whatever was held, the last part it takes is of the current configuration, whole.
        ASSERT_FALSE(m_first.parts.empty());
        EXPECT_EQ(m_first.parts.back().number, 2U);
        EXPECT_EQ(m_first.parts.back().parts, 1U);
        EXPECT_EQ(m_first.parts.back().entries_count, 4U);
    }

    TEST_F(GroundConfigFewSlotsTest, TheObjectRetriesEveryPeriod)
    {
        m_storeEvents.start(m_store);
        m_storeEvents.runUntilIdle();
        fillTheFirst();

        // The timer posts the retry, and the object runs it: the third part goes.
        advance(CONFIG_RETRY_PERIOD);
        m_storeEvents.runUntilIdle();
        advance(datalink::RELIABLE_RETRY);

        ASSERT_EQ(m_first.parts.size(), 3U);
        EXPECT_EQ(m_first.parts.at(2).part, 2U);
    }

    TEST_F(GroundConfigFewSlotsTest, AStoppedStoreRetriesNoMore)
    {
        m_storeEvents.start(m_store);
        m_storeEvents.runUntilIdle();
        fillTheFirst();
        advance(CONFIG_RETRY_PERIOD);
        ASSERT_EQ(m_storeEvents.pending(), 1U);

        // Stopped once the retry was posted: the retry is stale, and none comes after.
        m_store.stop();
        m_storeEvents.runUntilIdle();
        advance(CONFIG_RETRY_PERIOD + datalink::RELIABLE_RETRY);
        m_storeEvents.runUntilIdle();

        EXPECT_EQ(m_storeEvents.pending(), 0U);
        EXPECT_EQ(m_first.parts.size(), 2U);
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

        /** @brief Write the file in place, as an editor that truncates does */
        void save(std::string_view text) const
        {
            std::ofstream file{m_path, std::ios::trunc};
            file << text;
        }

        /** @brief Read the file twice, as the object does: a content that stays is taken */
        void pollTwice()
        {
            m_file.pollOnce();
            m_file.pollOnce();
        }

        /** @brief Start the file, then its object, as the backend does, and run the start */
        void startFile()
        {
            m_file.start();
            m_fileEvents.start(m_file);
            m_fileEvents.runUntilIdle();
        }

        /** @brief Let time pass, the object of the file run at each step of the system clock */
        void elapse(act::os::Clock::duration duration)
        {
            for (act::os::Clock::duration elapsed{}; elapsed < duration;
                 elapsed += datalink::TICK_PERIOD)
            {
                advance(datalink::TICK_PERIOD);
                m_fileEvents.runUntilIdle();
            }
        }

        /** @brief Count the lines logged that hold a text */
        [[nodiscard]] std::size_t logged(std::string_view text) const
        {
            return static_cast<std::size_t>(
                std::ranges::count_if(m_ground.sink.lines, [text](const std::string &line) {
                    return line.find(text) != std::string::npos;
                }));
        }

        /** @brief Get a folder of its own under the temporary directory; not made yet */
        static std::filesystem::path UniqueFolder()
        {
            return std::filesystem::temp_directory_path() /
                   ("telemetry-ground-config-" +
                    std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        }

        std::filesystem::path m_folder{UniqueFolder()};
        std::filesystem::path m_path{m_folder / "telemetry.yaml"};
        datalink::ReliableSenderBuffers<1, SLOTS> m_senderBuffers;
        /** @brief The thread of the store, not run: nothing is pending */
        act::ao::ManualActiveObject<ConfigStoreEvent> m_storeEvents{
            TelemetryConfigStore::QUEUE_CAPACITY};
        TelemetryConfigStore m_store{
            m_clocks, m_ground.manager, m_ground.diag, m_storeEvents, m_senderBuffers.storage()};
        /** @brief The thread of the file, run by elapse(); before the file, which posts to it */
        act::ao::ManualActiveObject<ConfigFileEvent> m_fileEvents{
            TelemetryConfigFile::QUEUE_CAPACITY};
        TelemetryConfigFile m_file{m_clocks, m_ground.diag, m_fileEvents, m_store, m_path};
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
        startFile();
        ASSERT_EQ(m_store.current().entries.size(), 1U);

        save("imu: 10\nbaro: 20\n");
        elapse(std::chrono::seconds{1});

        ASSERT_EQ(m_store.current().entries.size(), 2U);
        EXPECT_EQ(m_store.current().entries.at(1).path, "baro");
        EXPECT_EQ(m_store.current().entries.at(1).hz, 20);
    }

    TEST_F(GroundConfigFileTest, ThePollsStartWithTheObject)
    {
        save("imu: 10\n");
        m_file.start();
        save("imu: 10\nbaro: 20\n");

        // The start waits for the object: no poll is due before it runs.
        advance(std::chrono::seconds{1});
        EXPECT_EQ(m_fileEvents.pending(), 1U);
        EXPECT_EQ(m_store.current().entries.size(), 1U);

        m_fileEvents.start(m_file);
        m_fileEvents.runUntilIdle();
        elapse(std::chrono::seconds{1});
        EXPECT_EQ(m_store.current().entries.size(), 2U);
    }

    TEST_F(GroundConfigFileTest, AStoppedFileIsPolledNoMore)
    {
        save("imu: 10\n");
        startFile();
        save("imu: 10\nbaro: 20\n");
        // One poll reads the new content: the next one would take it.
        elapse(CONFIG_POLL_PERIOD);

        // Stopped once the next poll is posted: it is stale, and none runs from now on.
        advance(CONFIG_POLL_PERIOD);
        ASSERT_EQ(m_fileEvents.pending(), 1U);
        m_file.stop();
        elapse(std::chrono::seconds{2});

        EXPECT_EQ(m_fileEvents.pending(), 0U);
        EXPECT_EQ(m_store.current().entries.size(), 1U);
    }

    TEST_F(GroundConfigFileTest, AStableSaveIsTakenAtTheSecondPoll)
    {
        save("imu: 10\n");
        pollTwice();
        ASSERT_EQ(m_store.current().entries.size(), 1U);

        save("imu: 10\nbaro: 20\n");
        m_file.pollOnce();
        EXPECT_EQ(m_store.current().entries.size(), 1U);
        m_file.pollOnce();

        ASSERT_EQ(m_store.current().entries.size(), 2U);
        EXPECT_EQ(m_store.current().entries.at(1).hz, 20);
    }

    TEST_F(GroundConfigFileTest, AHalfWrittenSaveIsNotTaken)
    {
        save("imu: 10\n");
        pollTwice();

        // Read by one poll, then written whole: only the whole one is applied, and logged of
        // nothing: the half was never a content to refuse.
        save("imu: 10\nba");
        m_file.pollOnce();
        save("imu: 10\nbaro: 20\n");
        m_file.pollOnce();
        EXPECT_EQ(m_store.current().entries.size(), 1U);
        m_file.pollOnce();

        ASSERT_EQ(m_store.current().entries.size(), 2U);
        EXPECT_EQ(m_store.current().entries.at(1).path, "baro");
        EXPECT_EQ(logged("refused"), 0U);
    }

    TEST_F(GroundConfigFileTest, AnEmptyFileReadOnceIsNotTaken)
    {
        save("imu: 10\n");
        pollTwice();

        // The truncation of a save in place: empty is valid YAML, but only for one poll.
        save("");
        m_file.pollOnce();
        EXPECT_EQ(m_store.current().entries.size(), 1U);
        save("imu: 10\nbaro: 20\n");
        pollTwice();

        EXPECT_EQ(m_store.current().entries.size(), 2U);
    }

    TEST_F(GroundConfigFileTest, AnEmptyFileThatStaysIsTaken)
    {
        save("imu: 10\n");
        pollTwice();

        save("");
        pollTwice();

        EXPECT_TRUE(m_store.current().entries.empty());
    }

    TEST_F(GroundConfigFileTest, ABrokenSaveKeepsTheConfig)
    {
        save("imu: 10\n");
        pollTwice();
        ASSERT_EQ(m_store.current().entries.size(), 1U);

        save("imu: [1\n");
        pollTwice();
        m_file.pollOnce();
        save("imu: 99999\n");
        pollTwice();
        m_file.pollOnce();

        ASSERT_EQ(m_store.current().entries.size(), 1U);
        EXPECT_EQ(m_store.current().entries.at(0).hz, 10);
        // Each broken content is refused and logged once, not at each poll.
        EXPECT_EQ(logged("refused"), 2U);
    }

    TEST_F(GroundConfigFileTest, AMissingFileIsEverythingOff)
    {
        ASSERT_EQ(m_store.set(makeConfig(2)), SetResult::OK);

        pollTwice();
        m_file.pollOnce();
        m_file.pollOnce();

        EXPECT_TRUE(m_store.current().entries.empty());
        // Logged once, not at each poll.
        EXPECT_EQ(logged("missing"), 1U);
    }

    TEST_F(GroundConfigFileTest, AFileThatAppearsIsTaken)
    {
        pollTwice();
        ASSERT_TRUE(m_store.current().entries.empty());

        save("baro: 5\n");
        pollTwice();

        EXPECT_EQ(m_store.current().entries.size(), 1U);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
