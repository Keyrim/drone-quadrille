#include "lanes_fixture.hpp"
#include "recording_writer.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/linux/config_store_event.hpp"
#include "telemetry/linux/ground_config.hpp"
#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"
#include "telemetry/linux/telemetry_config_store.hpp"
#include "telemetry/linux/telemetry_receiver.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/datalink_telemetry_uplink.hpp"
#include "telemetry/services/telemetry_config_receiver.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_manager.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/types/telemetry_event.hpp"
#include "telemetry/utilities/counts.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/manual_active_object.hpp>
#include <act_os/clock.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numeric>
#include <span>
#include <string>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the rates,
    // the times and the slots of the cases are the data of the tests

    using std::chrono::microseconds;
    using std::chrono::milliseconds;
    using std::chrono::seconds;

    constexpr std::size_t DESCRIPTION_SLOTS = 4;
    constexpr std::size_t SAMPLE_BLOCKS = 8;
    constexpr std::int64_t MS = 1000;

    /** @brief The channels of the group of the tests: the time in ms, its opposite, and a pressure
     *         that never changes, the one with an offset */
    constexpr std::array<ChannelSpec, 3> CHANNELS{
        {{.name = "ms", .unit = "ms", .scale = 1.0F},
         {.name = "minus", .unit = "ms", .scale = 1.0F},
         {.name = "p", .unit = "Pa", .scale = 0.5F, .offset = 101325.0F}}};

    constexpr float PRESSURE = 101326.5F;      ///< The pressure, 3 counts over its offset
    constexpr std::int16_t PRESSURE_COUNT = 3; ///< Its count

    /** @brief A drone's telemetry with one group, `check.g`, of three channels */
    struct DroneTelemetry
    {
        DroneTelemetry(time::Clocks clocks,
                       diag::DiagManager &diag,
                       AbsTelemetryUplink &uplink,
                       std::uint32_t start,
                       std::size_t slots)
            : events(TelemetryManager::QUEUE_CAPACITY),
              manager(clocks, diag, events, uplink, start, slots),
              node(manager.createNode("check")),
              group(node.createGroup("g", 1000, CHANNELS))
        {
        }

        /** @brief Start the manager, then its object, as a program does
         *  @return True if the manager started */
        [[nodiscard]] bool start()
        {
            if (!manager.init())
            {
                return false;
            }
            events.start(manager);
            events.runUntilIdle();
            return true;
        }

        /** @brief The thread of telemetry, run by the test; before the manager, which posts to
         *         it */
        act::ao::ManualActiveObject<TelemetryEvent> events;
        TelemetryManager manager;
        TelemetryNode node;
        TelemetryGroup group;
    };

    /** @brief Check a row: one group, whose three counts are right, after the row before */
    void checkRow(const GroundRow &row, std::int64_t beforeUs)
    {
        EXPECT_GT(row.timeUs, beforeUs);
        ASSERT_EQ(row.samples.size(), 1U);
        const auto &counts = row.samples.at(0);
        EXPECT_EQ(counts.at(0), row.timeUs / MS);
        EXPECT_EQ(counts.at(1), -(row.timeUs / MS));
        EXPECT_EQ(counts.at(2), PRESSURE_COUNT);
    }

    /** @brief Check the rows of a writer: one per sample kept, in order of time @return The rows */
    const std::vector<GroundRow> &checkedRows(const RecordingWriter &writer)
    {
        std::int64_t beforeUs = -1;
        for (const GroundRow &row : writer.rows)
        {
            checkRow(row, beforeUs);
            beforeUs = row.timeUs;
        }
        return writer.rows;
    }

    /** @brief The sum of the samples lost that the rows tell */
    std::uint64_t lostIn(const std::vector<GroundRow> &rows)
    {
        return std::accumulate(
            rows.begin(),
            rows.end(),
            std::uint64_t{0},
            [](std::uint64_t sum, const GroundRow &row) { return sum + row.lost; });
    }

    /**
     * @brief The ground, the drone and the means to run the whole path in one thread, the lane of
     * the drone holding `BLOCKS` blocks for a cut of the link
     */
    template <std::size_t BLOCKS>
    class TelemetryPathFixture : public LanesFixture<BLOCKS>
    {
      protected:
        using Base = LanesFixture<BLOCKS>;

        /** @brief Start the nodes, then the object of the store, as the backend does */
        void SetUp() override
        {
            Base::SetUp();
            if (this->HasFatalFailure())
            {
                return;
            }
            m_storeEvents.start(m_store);
            m_storeEvents.runUntilIdle();
        }

        /** @brief Move the system clock by one step, then run the datalink of each node, then the
         *         thread of telemetry of the drone and of the store, then the datalink again */
        void tick(DroneTelemetry &drone)
        {
            this->advance(datalink::TICK_PERIOD);
            drone.events.runUntilIdle();
            m_storeEvents.runUntilIdle();
            this->settle();
        }

        /** @brief Let time pass with nothing published */
        void idle(DroneTelemetry &drone, act::os::Clock::duration duration)
        {
            for (act::os::Clock::duration elapsed{}; elapsed < duration;
                 elapsed += datalink::TICK_PERIOD)
            {
                tick(drone);
            }
        }

        /** @brief Publish one sample a millisecond for a time; the logical time goes on from the
         *         last call */
        void publish(DroneTelemetry &drone, std::int64_t ms)
        {
            for (std::int64_t done = 0; done < ms; done += 10)
            {
                for (int i = 0; i < 10; ++i, ++m_ms)
                {
                    const auto value = static_cast<float>(m_ms);
                    drone.group.publish(act::os::Clock::time_point{microseconds{m_ms * MS}},
                                        {value, -value, PRESSURE});
                }
                tick(drone);
            }
        }

        /** @brief Set the rate of `check` in the store, and let it reach the drone */
        void configure(DroneTelemetry &drone, std::uint16_t hz)
        {
            ASSERT_EQ(m_store.set(GroundConfig{.entries = {{.path = "check", .hz = hz}}}),
                      TelemetryConfigStore::SetResult::OK);
            idle(drone, milliseconds{500});
        }

        /** @brief Start the telemetry of the drone, over its configuration receiver, and let the
         *         nodes appear */
        void startDrone(std::uint32_t start)
        {
            m_first = std::make_unique<DroneTelemetry>(this->m_clocks,
                                                       this->m_drone.diag,
                                                       m_uplink,
                                                       start,
                                                       BLOCKS);
            ASSERT_TRUE(m_first->start());
            m_configReceiver = std::make_unique<TelemetryConfigReceiver>(this->m_drone.manager,
                                                                         m_first->manager,
                                                                         this->m_drone.diag,
                                                                         m_configStreams.streams());
            this->advance(datalink::ANNOUNCE_PERIOD);
        }

        /** @brief Send a block of samples of a start, with no sample, and let it reach the ground
         */
        void sendBlockOf(std::uint32_t start)
        {
            // The format, the start, then the configuration, the samples lost and the time at 0.
            const std::array<std::uint8_t, 8> bytes{SAMPLE_BLOCK_FORMAT,
                                                    static_cast<std::uint8_t>(start)};
            const std::span<std::uint8_t> place = m_uplink.openBlock();
            ASSERT_FALSE(place.empty());
            std::ranges::copy(bytes, place.begin());
            m_uplink.sealBlock(bytes.size());
            idle(*m_first, milliseconds{100});
        }

        std::int64_t m_ms{0}; ///< The logical time of the next sample, in ms

        // The ground
        datalink::ReliableReceiverBuffers<Base::NODES> m_descriptionStreams;
        datalink::ReliableSenderBuffers<1, 4> m_configSlots;
        RecordingWriterFactory m_factory;
        /** @brief The thread of the store, run by the test; before the store, which posts to it */
        act::ao::ManualActiveObject<ConfigStoreEvent> m_storeEvents{
            TelemetryConfigStore::QUEUE_CAPACITY};
        TelemetryConfigStore m_store{this->m_clocks,
                                     this->m_ground.manager,
                                     this->m_ground.diag,
                                     m_storeEvents,
                                     m_configSlots.storage()};
        TelemetryReceiver m_receiver{this->m_ground.manager,
                                     this->m_groundLane,
                                     this->m_ground.diag,
                                     m_factory,
                                     m_descriptionStreams.streams()};

        // The drone
        datalink::ReliableReceiverBuffers<Base::NODES> m_configStreams;
        datalink::ReliableSenderBuffers<1, DESCRIPTION_SLOTS> m_descriptionSlots;
        DatalinkTelemetryUplink m_uplink{
            this->m_drone.manager, this->m_droneLane, m_descriptionSlots.storage()};
        std::unique_ptr<TelemetryConfigReceiver> m_configReceiver;
        std::unique_ptr<DroneTelemetry> m_first;
    };

    using TelemetryPathTest = TelemetryPathFixture<SAMPLE_BLOCKS>;
    using SmallUplinkPathTest = TelemetryPathFixture<4>;

    TEST_F(TelemetryPathTest, ConfigThenRowsReachTheWriter)
    {
        startDrone(1);
        configure(*m_first, 250);

        publish(*m_first, 1000);
        idle(*m_first, seconds{1});
        m_receiver.flush();

        ASSERT_EQ(m_factory.writers.size(), 1U);
        const RecordingWriter &writer = m_factory.writers.front();
        ASSERT_EQ(writer.opened.size(), 1U);
        EXPECT_EQ(writer.opened.front().drone, DRONE_ID);
        ASSERT_EQ(writer.opened.front().groups.size(), 1U);
        EXPECT_EQ(writer.opened.front().groups.front().path, "check.g");
        EXPECT_EQ(writer.opened.front().groups.front().appliedHz, 250);
        EXPECT_EQ(checkedRows(writer).size(), 250U);
        EXPECT_EQ(lostIn(writer.rows), 0U);
        EXPECT_EQ(writer.closes, 1);
    }

    TEST_F(TelemetryPathTest, AnOffsetReachesTheWriter)
    {
        startDrone(1);
        configure(*m_first, 250);

        publish(*m_first, 100);
        idle(*m_first, seconds{1});
        m_receiver.flush();

        ASSERT_EQ(m_factory.writers.size(), 1U);
        const RecordingWriter &writer = m_factory.writers.front();
        ASSERT_EQ(writer.opened.size(), 1U);
        const std::vector<ChannelInfo> &channels = writer.opened.front().groups.at(0).channels;
        ASSERT_EQ(channels.size(), CHANNELS.size());
        EXPECT_FLOAT_EQ(channels.at(0).offset, 0.0F);
        EXPECT_FLOAT_EQ(channels.at(2).offset, 101325.0F);
        // The pressure, as a writer reads it from its count.
        ASSERT_FALSE(writer.rows.empty());
        const std::int16_t count = writer.rows.back().samples.at(0).at(2);
        EXPECT_FLOAT_EQ(fromCount(count, channels.at(2).scale, channels.at(2).offset), PRESSURE);
    }

    TEST_F(TelemetryPathTest, AShortCutLeavesNoGap)
    {
        startDrone(1);
        configure(*m_first, 100);

        publish(*m_first, 1000);
        setLinkDown(true);
        publish(*m_first, 2000);
        setLinkDown(false);
        publish(*m_first, 1000);
        idle(*m_first, seconds{5});
        m_receiver.flush();

        ASSERT_EQ(m_factory.writers.size(), 1U);
        EXPECT_EQ(checkedRows(m_factory.writers.front()).size(), 400U);
        EXPECT_EQ(lostIn(m_factory.writers.front().rows), 0U);
    }

    TEST_F(SmallUplinkPathTest, ALongCutCountsTheLoss)
    {
        startDrone(1);
        configure(*m_first, 100);

        publish(*m_first, 1000);
        setLinkDown(true);
        publish(*m_first, 10'000);
        setLinkDown(false);
        publish(*m_first, 2000);
        idle(*m_first, seconds{10});
        m_receiver.flush();

        ASSERT_EQ(m_factory.writers.size(), 1U);
        const RecordingWriter &writer = m_factory.writers.front();
        const std::uint64_t lost = lostIn(checkedRows(writer));
        // 13 s at 100 Hz: each sample kept is a row, or counted lost
        EXPECT_GT(lost, 0U);
        EXPECT_EQ(writer.rows.size() + lost, 1300U);
    }

    TEST_F(TelemetryPathTest, ANewStartClosesTheOldFile)
    {
        startDrone(1);
        configure(*m_first, 250);
        publish(*m_first, 1000);
        idle(*m_first, seconds{1});
        m_first->manager.stop();

        // The drone starts again: its logical time too
        m_ms = 0;
        DroneTelemetry second{m_clocks, m_drone.diag, m_uplink, 2, SAMPLE_BLOCKS};
        ASSERT_TRUE(second.start());
        telemetry_Config part = telemetry_Config_init_zero;
        part.number = 1;
        part.parts = 1;
        part.entries_count = 1;
        std::copy_n("check", 6, static_cast<char *>(part.entries[0].path));
        part.entries[0].rate_hz = 250;
        second.manager.takeConfigPart(part);
        idle(second, milliseconds{500});
        publish(second, 500);
        idle(second, seconds{1});

        ASSERT_EQ(m_factory.writers.size(), 2U);
        // The old file holds all of its rows and is closed, the new one is open
        EXPECT_EQ(m_factory.writers.at(0).closes, 1);
        EXPECT_EQ(checkedRows(m_factory.writers.at(0)).size(), 250U);
        EXPECT_EQ(m_factory.writers.at(0).opened.front().start, 1U);
        EXPECT_EQ(m_factory.writers.at(1).opened.size(), 1U);
        EXPECT_EQ(m_factory.writers.at(1).opened.front().start, 2U);
        EXPECT_EQ(m_factory.writers.at(1).closes, 0);

        m_receiver.flush();
        EXPECT_EQ(checkedRows(m_factory.writers.at(1)).size(), 125U);
        EXPECT_EQ(m_factory.writers.at(1).closes, 1);
    }

    TEST_F(TelemetryPathTest, ARecordOfAClosedStartIsDropped)
    {
        startDrone(1);
        sendBlockOf(1);
        sendBlockOf(2);
        ASSERT_EQ(m_factory.writers.size(), 2U);

        // Stray blocks of the start 1, which the start 2 closed
        sendBlockOf(1);
        sendBlockOf(1);

        EXPECT_EQ(m_factory.writers.size(), 2U);
        EXPECT_EQ(m_factory.writers.at(1).closes, 0);
        EXPECT_EQ(m_receiver.recordsOfClosedStartsDropped(), 2U);
        // Logged once for the start
        const auto &lines = m_ground.sink.lines;
        EXPECT_EQ(std::count_if(lines.begin(),
                                lines.end(),
                                [](const std::string &line) {
                                    return line.find("closed start 1") != std::string::npos;
                                }),
                  1);
    }

    TEST_F(TelemetryPathTest, AFifthStartForgetsTheOldest)
    {
        startDrone(1);
        for (std::uint32_t start = 1; start <= 6; ++start)
        {
            sendBlockOf(start);
        }
        ASSERT_EQ(m_factory.writers.size(), 6U);

        // The starts 2 to 5 are remembered as closed, the start 1 is not
        sendBlockOf(2);
        EXPECT_EQ(m_factory.writers.size(), 6U);
        EXPECT_EQ(m_receiver.recordsOfClosedStartsDropped(), 1U);
        sendBlockOf(1);
        EXPECT_EQ(m_factory.writers.size(), 7U);
        EXPECT_EQ(m_receiver.recordsOfClosedStartsDropped(), 1U);
    }

    TEST_F(TelemetryPathTest, ALostDroneKeepsItsFile)
    {
        startDrone(1);
        configure(*m_first, 100);
        publish(*m_first, 3000);
        idle(*m_first, milliseconds{300});
        const RecordingWriter &writer = m_factory.writers.front();
        // The last two seconds are held for the rows that may come before them
        EXPECT_LT(writer.rows.size(), 300U);

        setLinkDown(true);
        idle(*m_first, seconds{3});

        // Lost: its rows are written, its file stays open
        EXPECT_EQ(writer.rows.size(), 300U);
        EXPECT_EQ(writer.closes, 0);

        setLinkDown(false);
        publish(*m_first, 1000);
        idle(*m_first, seconds{1});
        m_receiver.flush();

        ASSERT_EQ(m_factory.writers.size(), 1U);
        EXPECT_EQ(writer.opened.size(), 1U);
        EXPECT_EQ(checkedRows(writer).size(), 400U);
        EXPECT_EQ(writer.closes, 1);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
