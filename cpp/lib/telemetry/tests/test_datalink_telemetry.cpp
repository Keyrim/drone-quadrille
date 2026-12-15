#include "datalink_fixture.hpp"

#include "capture_log_sink.hpp"
#include "fake_uplink.hpp"
#include "manual_clock_driver.hpp"
#include "manual_telemetry_driver.hpp"
#include "recording_sample_sink.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/reliable_receiver.hpp"
#include "datalink/services/reliable_sender.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/take_result.hpp"
#include "diag/services/diag_manager.hpp"
#include "telemetry.pb.h"
#include "telemetry/linux/thread_telemetry_driver.hpp"
#include "telemetry/models/queued_sample.hpp"
#include "telemetry/models/rate_entry.hpp"
#include "telemetry/services/abs_telemetry_driver.hpp"
#include "telemetry/services/abs_telemetry_driver_listener.hpp"
#include "telemetry/services/abs_telemetry_uplink.hpp"
#include "telemetry/services/datalink_telemetry.hpp"
#include "telemetry/services/datalink_telemetry_uplink.hpp"
#include "telemetry/services/telemetry_config_receiver.hpp"
#include "telemetry/services/telemetry_manager.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/services/telemetry_tree.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <span>
#include <thread>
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

    time::TimePoint<time::LogicalClock> at(std::int64_t us)
    {
        return time::TimePoint<time::LogicalClock>{microseconds{us}};
    }

    /** @brief Keeps the records of the ground takes */
    class GroundTelemetry
    {
      public:
        GroundTelemetry(datalink::DatalinkManager &manager,
                        std::span<datalink::ReliableReceiveState> sampleStreams,
                        std::span<datalink::ReliableReceiveState> descriptionStreams)
            : samplesReceiver(
                  manager.receiveReliable<telemetry_Samples, &GroundTelemetry::onSamples>(
                      *this, sampleStreams)),
              descriptionsReceiver(
                  manager.receiveReliable<telemetry_Description, &GroundTelemetry::onDescription>(
                      *this, descriptionStreams))
        {
        }

        std::vector<telemetry_Samples> samples;          ///< The records of samples taken
        std::vector<telemetry_Description> descriptions; ///< The descriptions taken

      private:
        datalink::TakeResult onSamples(datalink::NodeId /*source*/, const telemetry_Samples &record)
        {
            samples.push_back(record);
            return datalink::TakeResult::OK;
        }

        datalink::TakeResult onDescription(datalink::NodeId /*source*/,
                                           const telemetry_Description &record)
        {
            descriptions.push_back(record);
            return datalink::TakeResult::OK;
        }

      public:
        datalink::ReliableReceiver samplesReceiver;      ///< Takes the samples
        datalink::ReliableReceiver descriptionsReceiver; ///< Takes the descriptions
    };

    class DatalinkTelemetryTest : public datalink::DatalinkFixture
    {
      protected:
        datalink::ReliableReceiverBuffers<NODES> m_sampleStreams;
        datalink::ReliableReceiverBuffers<NODES> m_descriptionStreams;
        datalink::ReliableSenderBuffers<1, SLOTS> m_sampleSlots;
        datalink::ReliableSenderBuffers<1, SLOTS> m_descriptionSlots;
    };

    TEST_F(DatalinkTelemetryTest, TheUplinkReachesTheBackend)
    {
        GroundTelemetry ground{m_ground.manager,
                               m_sampleStreams.streams(),
                               m_descriptionStreams.streams()};
        advance(datalink::ANNOUNCE_PERIOD);
        DatalinkTelemetryUplink uplink{m_drone.manager,
                                       m_sampleSlots.storage(),
                                       m_descriptionSlots.storage()};

        telemetry_Samples samples = telemetry_Samples_init_zero;
        samples.start = 7;
        samples.config = 3;
        samples.lost = 2;
        samples.first_time_us = -5;
        samples.rows.size = 4;
        const std::array<std::uint8_t, 4> rows{1, 2, 3, 4};
        std::memcpy(samples.rows.bytes, rows.data(), rows.size());
        telemetry_Description description = telemetry_Description_init_zero;
        description.start = 7;
        description.groups = 1;
        std::memcpy(description.path, "imu.gyro", 8);
        description.natural_hz = 1000;

        ASSERT_EQ(uplink.sendSamples(samples), SendResult::OK);
        ASSERT_EQ(uplink.sendDescription(description), SendResult::OK);
        advance(datalink::RELIABLE_RETRY);

        ASSERT_EQ(ground.samples.size(), 1U);
        EXPECT_EQ(ground.samples.front().start, 7U);
        EXPECT_EQ(ground.samples.front().config, 3U);
        EXPECT_EQ(ground.samples.front().lost, 2U);
        EXPECT_EQ(ground.samples.front().first_time_us, -5);
        ASSERT_EQ(ground.samples.front().rows.size, 4U);
        EXPECT_EQ(std::memcmp(ground.samples.front().rows.bytes, rows.data(), rows.size()), 0);
        ASSERT_EQ(ground.descriptions.size(), 1U);
        EXPECT_STREQ(ground.descriptions.front().path, "imu.gyro");
        EXPECT_EQ(ground.descriptions.front().natural_hz, 1000U);
        EXPECT_EQ(uplink.samplesCounters().refusedFull, 0U);
    }

    TEST_F(DatalinkTelemetryTest, AFullUplinkAnswersFull)
    {
        datalink::ReliableSenderBuffers<1, 1> oneSample;
        datalink::ReliableSenderBuffers<1, 1> oneDescription;
        // No receiver on the ground: nothing is acknowledged.
        advance(datalink::ANNOUNCE_PERIOD);
        DatalinkTelemetryUplink uplink{m_drone.manager,
                                       oneSample.storage(),
                                       oneDescription.storage()};
        const telemetry_Samples samples = telemetry_Samples_init_zero;
        const telemetry_Description description = telemetry_Description_init_zero;

        EXPECT_EQ(uplink.sendSamples(samples), SendResult::OK);
        EXPECT_EQ(uplink.sendSamples(samples), SendResult::FULL);
        EXPECT_EQ(uplink.samplesCounters().refusedFull, 1U);
        EXPECT_EQ(uplink.sendDescription(description), SendResult::OK);
        EXPECT_EQ(uplink.sendDescription(description), SendResult::FULL);
    }

    TEST_F(DatalinkTelemetryTest, AConfigOfTheBackendReachesTheManager)
    {
        FakeUplink fake;
        ManualTelemetryDriver driver;
        TelemetryManager manager{m_time, m_drone.diag, driver, fake, 1, SLOTS};
        ASSERT_TRUE(manager.init());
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
        driver.runPending();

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

        /** @brief The counts of the first sample of a group, in the order pushed */
        [[nodiscard]] std::vector<std::int16_t> countsOf(std::uint8_t group,
                                                         std::size_t channels) const
        {
            std::vector<std::int16_t> counts;
            for (const QueuedSample &sample : m_sink.samples)
            {
                if (sample.group == group)
                {
                    counts.push_back(sample.counts.at(0));
                    EXPECT_EQ(sample.channels, channels);
                }
            }
            return counts;
        }

        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
            ASSERT_TRUE(m_diag.init());
        }

        /** @brief Turn every group on */
        void switchOn()
        {
            const std::array<RateEntry, 1> entries{{{.path = "root", .hz = 10}}};
            EXPECT_TRUE(m_tree.applyRates(entries).changed);
        }

        time::ManualClockDriver m_system;
        time::ManualClockDriver m_logical;
        time::TimeManager m_time{m_system, m_logical};
        diag::CaptureLogSink m_log;
        diag::DiagManager m_diag{m_time, m_log};
        diag::Logger m_logger{m_diag.createLogger("telemetry")};
        RecordingSampleSink m_sink;
        ManualTelemetryDriver m_driver;
        TelemetryTree m_tree{m_logger, m_sink, m_driver};
    };

    TEST_F(CountersTest, TheCountersAreDeltas)
    {
        DatalinkTelemetry counts{m_tree.root(), 1};
        switchOn();
        const datalink::ReliableCounters none;

        counts.publish(at(0), CountersWith(5), none, none);
        counts.publish(at(SECOND_US), CountersWith(7), none, none);
        counts.publish(at(2 * SECOND_US), CountersWith(7 + BIG_JUMP), none, none);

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

        // Every 100 ms, the counter rising by 1: the gate of 1 Hz keeps the first and the one a
        // second after.
        for (std::uint32_t step = 0; step <= 10; ++step)
        {
            counts.publish(at(static_cast<std::int64_t>(step) * 100'000),
                           CountersWith(step + 1),
                           none,
                           none);
        }

        EXPECT_EQ(countsOf(0, 5), (std::vector<std::int16_t>{1, 10}));
    }

    TEST_F(CountersTest, TheReliableGroupHoldsTheTwoSenders)
    {
        DatalinkTelemetry counts{m_tree.root(), 1};
        switchOn();
        datalink::ReliableCounters logs;
        datalink::ReliableCounters samples;
        logs.refusedFull = 3;
        samples.refusedFull = 4;

        counts.publish(at(0), datalink::DatalinkCounters{}, logs, samples);

        ASSERT_EQ(m_sink.samples.size(), 4U);
        const QueuedSample &reliable = m_sink.samples.back();
        EXPECT_EQ(reliable.channels, 2U);
        EXPECT_EQ(reliable.counts.at(0), 3);
        EXPECT_EQ(reliable.counts.at(1), 4);
    }

    TEST_F(CountersTest, TwoLinksMakeTwoNodes)
    {
        DatalinkTelemetry counts{m_tree.root(), 2};
        switchOn();
        const datalink::ReliableCounters none;

        counts.publish(at(0), CountersWith(5), none, none);

        // link0.transport, link0.layer, link1.transport, link1.layer, node, reliable
        ASSERT_EQ(m_sink.samples.size(), 6U);
        EXPECT_EQ(m_sink.samples.at(0).counts.at(0), 5);
        EXPECT_EQ(m_sink.samples.at(1).counts.at(0), 5);
        EXPECT_EQ(m_sink.samples.at(2).counts.at(0), 6);
        EXPECT_EQ(m_sink.samples.at(3).counts.at(0), 6);
    }

    /** @brief Records where the listener ran, and holds it until the test lets it out */
    class ThreadListener final : public AbsTelemetryDriverListener
    {
      public:
        void onWakeUp() override
        {
            std::unique_lock guard{m_mutex};
            m_thread = std::this_thread::get_id();
            m_entered = true;
            m_changed.notify_all();
            m_changed.wait(guard, [this] { return m_open; });
            m_done = true;
        }

        bool waitEntered()
        {
            std::unique_lock guard{m_mutex};
            return m_changed.wait_for(guard, std::chrono::seconds(2), [this] { return m_entered; });
        }

        void open()
        {
            const std::scoped_lock guard{m_mutex};
            m_open = true;
            m_changed.notify_all();
        }

        std::thread::id thread()
        {
            const std::scoped_lock guard{m_mutex};
            return m_thread;
        }

        bool done()
        {
            const std::scoped_lock guard{m_mutex};
            return m_done;
        }

      private:
        std::mutex m_mutex;
        std::condition_variable m_changed;
        std::thread::id m_thread;
        bool m_entered{false};
        bool m_open{false};
        bool m_done{false};
    };

    TEST(ThreadTelemetryDriver, TheThreadDriverRunsTheListenerInItsThread)
    {
        ThreadListener listener;
        ThreadTelemetryDriver driver;
        ASSERT_EQ(driver.start(listener), AbsTelemetryDriver::StartResult::OK);

        driver.wakeUp();
        ASSERT_TRUE(listener.waitEntered());
        EXPECT_NE(listener.thread(), std::this_thread::get_id());

        std::thread release{[&listener] {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            listener.open();
        }};
        driver.stop();
        // stop() returns once the call in progress is done
        EXPECT_TRUE(listener.done());
        release.join();
    }

    TEST(ThreadTelemetryDriver, TheLockExcludes)
    {
        ThreadTelemetryDriver driver;
        driver.lock();
        std::atomic<bool> taken{false};
        std::thread other{[&] {
            driver.lock();
            taken = true;
            driver.unlock();
        }};
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        EXPECT_FALSE(taken.load());
        driver.unlock();
        other.join();
        EXPECT_TRUE(taken.load());
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
