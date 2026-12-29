#include "lanes_fixture.hpp"
#include "owned_sample.hpp"

#include "capture_log_sink.hpp"
#include "fake_uplink.hpp"
#include "recording_sample_sink.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/bulk_block.hpp"
#include "datalink/models/bulk_counters.hpp"
#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/bulk_lane.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/services/reliable_sender.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/take_result.hpp"
#include "diag/services/diag_manager.hpp"
#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/rate_entry.hpp"
#include "telemetry/services/abs_telemetry_uplink.hpp"
#include "telemetry/services/datalink_telemetry.hpp"
#include "telemetry/services/datalink_telemetry_uplink.hpp"
#include "telemetry/services/telemetry_config_receiver.hpp"
#include "telemetry/services/telemetry_manager.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/services/telemetry_tree.hpp"
#include "telemetry/types/telemetry_event.hpp"

#include <act_ao/manual_active_object.hpp>
#include <act_os/clock.hpp>
#include <act_os/mutex.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the counts
    // and the times of the cases are the data of the tests

    using std::chrono::microseconds;
    using SendResult = AbsTelemetryUplink::SendResult;

    constexpr std::size_t SLOTS = 4;
    constexpr std::uint32_t BIG_JUMP = 100'000;
    constexpr std::int16_t SATURATED = 32'767;
    constexpr std::int64_t SECOND_US = 1'000'000;

    act::os::Clock::time_point at(std::int64_t us)
    {
        return act::os::Clock::time_point{microseconds{us}};
    }

    /** @brief Keeps what the ground takes */
    class GroundTelemetry
    {
      public:
        GroundTelemetry(datalink::DatalinkManager &manager,
                        datalink::BulkLane &lane,
                        std::span<datalink::ReliableReceiveState> descriptionStreams)
            : descriptionsReceiver(
                  manager.receiveReliable<telemetry_Description, &GroundTelemetry::onDescription>(
                      *this, descriptionStreams))
        {
            lane.deliverTo<&GroundTelemetry::onSamples>(*this);
        }

        std::vector<std::vector<std::uint8_t>> samples;  ///< The blocks of samples taken
        std::vector<telemetry_Description> descriptions; ///< The descriptions taken

      private:
        void onSamples(const datalink::BulkBlock &block)
        {
            samples.emplace_back(block.payload.begin(), block.payload.end());
        }

        datalink::TakeResult onDescription(datalink::NodeId /*source*/,
                                           const telemetry_Description &record)
        {
            descriptions.push_back(record);
            return datalink::TakeResult::OK;
        }

      public:
        datalink::ReliableReceiver descriptionsReceiver; ///< Takes the descriptions
    };

    class DatalinkTelemetryTest : public LanesFixture<SLOTS>
    {
      protected:
        datalink::ReliableReceiverBuffers<NODES> m_descriptionStreams;
        datalink::ReliableSenderBuffers<1, SLOTS> m_descriptionSlots;
    };

    TEST_F(DatalinkTelemetryTest, TheUplinkReachesTheBackend)
    {
        const GroundTelemetry ground{m_ground.manager,
                                     m_groundLane,
                                     m_descriptionStreams.streams()};
        advance(datalink::ANNOUNCE_PERIOD);
        DatalinkTelemetryUplink uplink{m_drone.manager, m_droneLane, m_descriptionSlots.storage()};

        const std::array<std::uint8_t, 4> bytes{1, 2, 3, 4};
        telemetry_Description description = telemetry_Description_init_zero;
        description.start = 7;
        description.groups = 1;
        std::memcpy(description.path, "imu.gyro", 8);
        description.natural_hz = 1000;

        const std::span<std::uint8_t> place = uplink.openBlock();
        ASSERT_EQ(place.size(), SAMPLE_BLOCK_SIZE);
        std::ranges::copy(bytes, place.begin());
        uplink.sealBlock(bytes.size());
        ASSERT_EQ(uplink.sendDescription(description), SendResult::OK);
        advance(datalink::RELIABLE_RETRY);

        ASSERT_EQ(ground.samples.size(), 1U);
        EXPECT_EQ(ground.samples.front(), std::vector<std::uint8_t>(bytes.begin(), bytes.end()));
        ASSERT_EQ(ground.descriptions.size(), 1U);
        EXPECT_STREQ(ground.descriptions.front().path, "imu.gyro");
        EXPECT_EQ(ground.descriptions.front().natural_hz, 1000U);
        EXPECT_FALSE(uplink.isBehind());
    }

    TEST_F(DatalinkTelemetryTest, AFullUplinkGivesNoBlock)
    {
        datalink::ReliableSenderBuffers<1, 1> oneDescription;
        // No ground heard: nothing leaves.
        DatalinkTelemetryUplink uplink{m_drone.manager, m_droneLane, oneDescription.storage()};
        const telemetry_Description description = telemetry_Description_init_zero;

        for (std::size_t i = 0; i < SLOTS; ++i)
        {
            ASSERT_FALSE(uplink.openBlock().empty());
            uplink.sealBlock(1);
        }

        EXPECT_TRUE(uplink.openBlock().empty());
        advance(datalink::ANNOUNCE_PERIOD);
        EXPECT_EQ(uplink.sendDescription(description), SendResult::OK);
        EXPECT_EQ(uplink.sendDescription(description), SendResult::FULL);
    }

    TEST_F(DatalinkTelemetryTest, IsBehindPastHalfOfItsBlocks)
    {
        datalink::ReliableSenderBuffers<1, 1> oneDescription;
        DatalinkTelemetryUplink uplink{m_drone.manager, m_droneLane, oneDescription.storage()};
        std::vector<bool> behind;
        for (std::size_t i = 0; i < SLOTS; ++i)
        {
            behind.push_back(uplink.isBehind());
            static_cast<void>(uplink.openBlock());
            uplink.sealBlock(1);
        }
        behind.push_back(uplink.isBehind());

        EXPECT_EQ(behind, (std::vector<bool>{false, false, false, true, true}));
    }

    TEST_F(DatalinkTelemetryTest, AConfigOfTheBackendReachesTheManager)
    {
        FakeUplink fake;
        act::ao::ManualActiveObject<TelemetryEvent> events{TelemetryManager::QUEUE_CAPACITY};
        TelemetryManager manager{m_clocks, m_drone.diag, events, fake, 1, SLOTS};
        ASSERT_TRUE(manager.init());
        events.start(manager);
        events.runUntilIdle();
        datalink::ReliableReceiverBuffers<NODES> configStreams;
        const TelemetryConfigReceiver receiver{m_drone.manager,
                                               manager,
                                               m_drone.diag,
                                               configStreams.streams()};
        datalink::ReliableSenderBuffers<1, SLOTS> configSlots;
        datalink::ReliableSender<telemetry_Config> sender{m_ground.manager, configSlots.storage()};
        advance(datalink::ANNOUNCE_PERIOD);

        telemetry_Config config = telemetry_Config_init_zero;
        config.number = 1;
        config.part = 0;
        config.parts = 1;
        config.entries_count = 1;
        std::memcpy(config.entries[0].path, "root", 4);
        config.entries[0].rate_hz = 10;
        ASSERT_EQ(sender.send(DRONE_ID, config), datalink::ReliableSendResult::OK);
        advance(datalink::RELIABLE_RETRY);
        events.runUntilIdle();

        EXPECT_EQ(manager.stats().config, 1U);
        manager.stop();
    }

    class CountersTest : public ::testing::Test
    {
      protected:
        /** @brief Counters whose first channel of each group holds a value */
        static datalink::DatalinkCounters CountersWith(std::uint32_t value)
        {
            datalink::DatalinkCounters made;
            made.transport.at(0).droppedCobs = value;
            made.transport.at(1).droppedCobs = value + 1;
            made.link.at(0).failedAfterRetries = value;
            made.link.at(1).failedAfterRetries = value + 1;
            made.node.noRoute = value;
            return made;
        }

        /** @brief The counts of the first sample of a group, in the order kept */
        [[nodiscard]] std::vector<std::int16_t> countsOf(std::uint8_t group,
                                                         std::size_t channels) const
        {
            std::vector<std::int16_t> counts;
            for (const OwnedSample &sample : m_sink.samples)
            {
                if (sample.group == group)
                {
                    counts.push_back(sample.counts.at(0));
                    EXPECT_EQ(sample.counts.size(), channels);
                }
            }
            return counts;
        }

        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
        }

        /** @brief Turn every group on */
        void switchOn()
        {
            const std::array<RateEntry, 1> entries{{{.path = "root", .hz = 10}}};
            EXPECT_TRUE(m_tree.applyRates(entries).changed);
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        diag::CaptureLogSink m_log;
        diag::DiagManager m_diag{{.system = m_system, .logical = m_logical}, m_log};
        diag::Logger m_logger{m_diag.createLogger("telemetry")};
        RecordingSampleSink m_sink;
        act::os::Mutex m_mutex; ///< The lock of telemetry
        TelemetryTree m_tree{m_logger, m_sink, m_mutex};
    };

    TEST_F(CountersTest, TheCountersAreDeltas)
    {
        DatalinkTelemetry counts{m_tree.root(), 1};
        switchOn();
        const datalink::ReliableCounters none;
        const datalink::BulkCounters nothing;

        counts.publish(at(0), CountersWith(5), none, nothing);
        counts.publish(at(SECOND_US), CountersWith(7), none, nothing);
        counts.publish(at(2 * SECOND_US), CountersWith(7 + BIG_JUMP), none, nothing);

        // group 0 is datalink.link0.transport, the first channel droppedCobs
        EXPECT_EQ(countsOf(0, 5), (std::vector<std::int16_t>{5, 2, SATURATED}));
        // group 2 is datalink.node, the first channel noRoute
        EXPECT_EQ(countsOf(2, 5), (std::vector<std::int16_t>{5, 2, SATURATED}));
    }

    TEST_F(CountersTest, TheCountersCountSinceTheSampleKept)
    {
        DatalinkTelemetry counts{m_tree.root(), 1};
        const std::array<RateEntry, 1> entries{{{.path = "root", .hz = 1}}};
        EXPECT_TRUE(m_tree.applyRates(entries).changed);
        const datalink::ReliableCounters none;
        const datalink::BulkCounters nothing;

        // Every 100 ms, the counter rising by 1: the gate of 1 Hz keeps the first and the one a
        // second after.
        for (std::uint32_t step = 0; step <= 10; ++step)
        {
            counts.publish(at(static_cast<std::int64_t>(step) * 100'000),
                           CountersWith(step + 1),
                           none,
                           nothing);
        }

        EXPECT_EQ(countsOf(0, 5), (std::vector<std::int16_t>{1, 10}));
    }

    TEST_F(CountersTest, TheLastGroupsHoldTheLogsAndTheSamples)
    {
        DatalinkTelemetry counts{m_tree.root(), 1};
        switchOn();
        datalink::ReliableCounters logs;
        logs.refusedFull = 3;

        counts.publish(at(0), datalink::DatalinkCounters{}, logs, {.sent = 20, .resent = 4});

        ASSERT_EQ(m_sink.samples.size(), 5U);
        EXPECT_EQ(m_sink.samples.at(3).counts, (std::vector<std::int16_t>{3}));
        EXPECT_EQ(m_sink.samples.at(4).counts, (std::vector<std::int16_t>{20, 4}));
    }

    TEST_F(CountersTest, TwoLinksMakeTwoNodes)
    {
        DatalinkTelemetry counts{m_tree.root(), 2};
        switchOn();
        const datalink::ReliableCounters none;
        const datalink::BulkCounters nothing;

        counts.publish(at(0), CountersWith(5), none, nothing);

        // link0.transport, link0.layer, link1.transport, link1.layer, node, reliable, bulk
        ASSERT_EQ(m_sink.samples.size(), 7U);
        EXPECT_EQ(m_sink.samples.at(0).counts.at(0), 5);
        EXPECT_EQ(m_sink.samples.at(1).counts.at(0), 5);
        EXPECT_EQ(m_sink.samples.at(2).counts.at(0), 6);
        EXPECT_EQ(m_sink.samples.at(3).counts.at(0), 6);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
