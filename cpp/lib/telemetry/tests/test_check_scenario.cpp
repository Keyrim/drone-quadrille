#include "datalink_fixture.hpp"

#include "check_groups.hpp"
#include "check_phases.hpp"
#include "check_verdict.hpp"
#include "check_writer_factory.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "telemetry/constants/telemetry_timings.hpp"
#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/abs_telemetry_writer_factory.hpp"
#include "telemetry/linux/config_store_event.hpp"
#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"
#include "telemetry/linux/telemetry_config_store.hpp"
#include "telemetry/linux/telemetry_receiver.hpp"
#include "telemetry/models/sample_queue_buffers.hpp"
#include "telemetry/services/datalink_telemetry_uplink.hpp"
#include "telemetry/services/telemetry_config_receiver.hpp"
#include "telemetry/services/telemetry_manager.hpp"
#include "telemetry/types/telemetry_event.hpp"

#include <act_ao/manual_active_object.hpp>
#include <act_os/clock.hpp>

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace quadrille::telemetry
{
namespace
{

    /** @brief The records of samples the drone holds for a cut: the short cut of the shortened
     *         phases fits in them at 100 Hz, the long cut does not */
    constexpr std::size_t SAMPLE_SLOTS = 8;
    /** @brief The records of descriptions the drone holds, as its programs */
    constexpr std::size_t DESCRIPTION_SLOTS = 4;
    /** @brief The bytes of each of the two queues of the drone, those of the queues of the board */
    constexpr std::size_t QUEUE_SIZE = 1152;
    /** @brief The places of the sender of the configuration per drone, as the backend */
    constexpr std::size_t CONFIG_SLOTS = 18;
    /** @brief The longest a configuration takes from its setting to its description */
    constexpr act::os::Clock::duration APPLIED_WITHIN = std::chrono::seconds{1};
    /** @brief The cycles of the check in a step of datalink: one a millisecond */
    constexpr std::int64_t CYCLES_PER_STEP =
        std::chrono::duration_cast<std::chrono::milliseconds>(datalink::TICK_PERIOD).count();
    /** @brief The time of the cycle 0: a whole second */
    constexpr act::os::Clock::time_point ORIGIN{};

    /** @brief Write a report, for a failure */
    std::string describe(const CheckVerdict::Report &report)
    {
        return "rows " + std::to_string(report.rows) + ", wrong values " +
               std::to_string(report.wrongValues) + ", wrong times " +
               std::to_string(report.wrongTimes) + ", twice " + std::to_string(report.twice) +
               ", apart " + std::to_string(report.apart) + ", rows while off " +
               std::to_string(report.rowsWhileOff) + ", missing " + std::to_string(report.missing) +
               ", lost " + std::to_string(report.lost) + ", unchecked " +
               std::to_string(report.unchecked) + ", starts " + std::to_string(report.starts);
    }

    /** @brief A writer that gives every call to the verdict, the first count it writes changed */
    class TamperingWriter final : public AbsTelemetryWriter
    {
      public:
        explicit TamperingWriter(CheckVerdict &verdict)
            : m_verdict(verdict)
        {
        }

        [[nodiscard]] WriteResult open(const StartInfo &start) override
        {
            return m_verdict.open(start);
        }

        void onConfig(std::uint32_t config, std::span<const std::uint16_t> appliedHz) override
        {
            m_verdict.onConfig(config, appliedHz);
        }

        [[nodiscard]] WriteResult write(const GroundRow &row) override
        {
            if (m_tampered || row.samples.empty())
            {
                return m_verdict.write(row);
            }
            GroundRow changed = row;
            std::int16_t &count = changed.samples.begin()->second.at(0);
            count = static_cast<std::int16_t>(count ^ 1);
            m_tampered = true;
            return m_verdict.write(changed);
        }

        void close() override
        {
            m_verdict.close();
        }

      private:
        CheckVerdict &m_verdict;
        bool m_tampered{false};
    };

    /** @brief Makes the tampering writers */
    class TamperingWriterFactory final : public AbsTelemetryWriterFactory
    {
      public:
        explicit TamperingWriterFactory(CheckVerdict &verdict)
            : m_verdict(verdict)
        {
        }

        [[nodiscard]] std::unique_ptr<AbsTelemetryWriter> make() override
        {
            return std::make_unique<TamperingWriter>(m_verdict);
        }

      private:
        CheckVerdict &m_verdict;
    };

    /**
     * @brief The scenario of the checks of telemetry in one thread: the drone publishes the groups
     *        of the check each millisecond, the ground sets the configurations of the phases and
     *        checks every row, the link of the drone cut by the phases
     */
    class CheckScenarioTest : public datalink::DatalinkFixture
    {
      protected:
        /** @brief Start the receiver of the ground, then the telemetry of the drone and its
         *         receiver of the configuration, the groups made before; let the nodes appear */
        void SetUp() override
        {
            DatalinkFixture::SetUp();
            if (HasFatalFailure())
            {
                return;
            }
            m_storeEvents.start(m_store);
            m_storeEvents.runUntilIdle();
            m_receiver.emplace(m_ground.manager,
                               m_ground.diag,
                               writers(),
                               m_descriptionStreams.streams(),
                               m_sampleStreams.streams());
            ASSERT_TRUE(m_telemetry.init());
            m_events.start(m_telemetry);
            m_events.runUntilIdle();
            m_configReceiver.emplace(m_drone.manager,
                                     m_telemetry,
                                     m_drone.diag,
                                     m_configStreams.streams());
            advance(datalink::ANNOUNCE_PERIOD);
        }

        /** @brief The writers of the ground: those of the check, without CSV */
        virtual AbsTelemetryWriterFactory &writers()
        {
            return m_checkWriters;
        }

        /** @brief Publish the cycles of a step of datalink, then run the step on every node, the
         *         thread of telemetry of the drone included */
        void step()
        {
            for (std::int64_t i = 0; i < CYCLES_PER_STEP; ++i)
            {
                m_groups.publish(ORIGIN, m_cycle);
                ++m_cycle;
            }
            advance(datalink::TICK_PERIOD);
            m_events.runUntilIdle();
            m_storeEvents.runUntilIdle();
            settle();
        }

        /**
         * @brief Step through a phase, its configuration set, the link of the drone cut as it says
         * @return When the rates of the phase were described, from its start; none if never
         */
        std::optional<act::os::Clock::duration> run(const CheckPhase &phase)
        {
            std::optional<act::os::Clock::duration> appliedAfter;
            for (act::os::Clock::duration elapsed{}; elapsed < phase.length;
                 elapsed += datalink::TICK_PERIOD)
            {
                if (!appliedAfter.has_value() && m_verdict.lastApplied() == phase.applied)
                {
                    appliedAfter = elapsed;
                }
                m_drone.link().setDown(phase.cutFor > act::os::Clock::duration{} &&
                                       elapsed >= phase.cutAt &&
                                       elapsed < phase.cutAt + phase.cutFor);
                step();
            }
            return appliedAfter;
        }

        /** @brief Play a phase: set its configuration, cut the link of the drone as it says, and
         *         check that it is applied in time, and that nothing is lost unless expected */
        void play(const CheckPhase &phase)
        {
            SCOPED_TRACE(phase.name);
            const std::uint32_t lostBefore = m_verdict.report().lost;
            const std::uint32_t droneLostBefore = m_telemetry.stats().samplesLost;
            ASSERT_EQ(m_store.set(phase.config), TelemetryConfigStore::SetResult::OK);
            const std::optional<act::os::Clock::duration> appliedAfter = run(phase);
            if (!appliedAfter.has_value())
            {
                FAIL() << "the configuration is never described";
            }
            EXPECT_LE(*appliedAfter, APPLIED_WITHIN);
            if (!phase.lostExpected)
            {
                EXPECT_EQ(m_verdict.report().lost, lostBefore);
                EXPECT_EQ(m_telemetry.stats().samplesLost, droneLostBefore);
            }
        }

        /** @brief Let the rows held come, the drone still publishing, then write them all */
        void finish()
        {
            for (act::os::Clock::duration elapsed{}; elapsed < REORDER_WINDOW;
                 elapsed += datalink::TICK_PERIOD)
            {
                step();
            }
            if (!m_receiver.has_value())
            {
                FAIL() << "no receiver";
            }
            m_receiver->flush();
        }

        // The drone
        /** @brief The thread of telemetry, run by the test; before the manager, which posts to
         *         it */
        act::ao::ManualActiveObject<TelemetryEvent> m_events{TelemetryManager::QUEUE_CAPACITY};
        datalink::ReliableSenderBuffers<1, SAMPLE_SLOTS> m_sampleSlots;
        datalink::ReliableSenderBuffers<1, DESCRIPTION_SLOTS> m_descriptionSlots;
        DatalinkTelemetryUplink m_uplink{
            m_drone.manager, m_sampleSlots.storage(), m_descriptionSlots.storage()};
        SampleQueueBuffers<QUEUE_SIZE> m_queues;
        TelemetryManager m_telemetry{m_clocks,
                                     m_drone.diag,
                                     m_events,
                                     m_uplink,
                                     m_queues.storage(),
                                     FIRST_START,
                                     SAMPLE_SLOTS};
        CheckGroups m_groups{m_telemetry.root()};
        std::uint32_t m_cycle{0}; ///< The next cycle published
        datalink::ReliableReceiverBuffers<NODES> m_configStreams;
        std::optional<TelemetryConfigReceiver> m_configReceiver;

        // The ground
        datalink::ReliableReceiverBuffers<NODES> m_descriptionStreams;
        datalink::ReliableReceiverBuffers<NODES> m_sampleStreams;
        datalink::ReliableSenderBuffers<NODES, CONFIG_SLOTS> m_configSlots;
        /** @brief The thread of the store, run by the test; before the store, which posts to it */
        act::ao::ManualActiveObject<ConfigStoreEvent> m_storeEvents{
            TelemetryConfigStore::QUEUE_CAPACITY};
        TelemetryConfigStore m_store{
            m_clocks, m_ground.manager, m_ground.diag, m_storeEvents, m_configSlots.storage()};
        CheckVerdict m_verdict;
        CheckWriterFactory m_checkWriters{m_verdict, m_ground.diag, std::nullopt};
        std::optional<TelemetryReceiver> m_receiver;
    };

    /** @brief The scenario, a writer between the receiver and the verdict changing one count */
    class TamperedScenarioTest : public CheckScenarioTest
    {
      protected:
        AbsTelemetryWriterFactory &writers() override
        {
            return m_tamperingWriters;
        }

        TamperingWriterFactory m_tamperingWriters{m_verdict};
    };

    TEST(CheckVerdictTest, ASampleNotOfTheChannelsOfItsGroupIsOneWrongValue)
    {
        CheckVerdict verdict;
        StartInfo start;
        start.groups.push_back(GroupInfo{.path = std::string{CheckGroups::SLOW_PATH},
                                         .naturalHz = CheckGroups::SLOW_HZ,
                                         .appliedHz = CheckGroups::SLOW_HZ,
                                         .channels = {ChannelInfo{}, ChannelInfo{}}});
        ASSERT_EQ(verdict.open(start), AbsTelemetryWriter::WriteResult::OK);
        verdict.onConfig(1, std::array<std::uint16_t, 1>{CheckGroups::SLOW_HZ});
        GroundRow row;
        row.config = 1;
        row.samples[0] = {expectedCount(CheckGroups::SLOW_PATH, 0, 0)}; // one count short
        ASSERT_EQ(verdict.write(row), AbsTelemetryWriter::WriteResult::OK);

        EXPECT_EQ(verdict.report().wrongValues, 1U);
    }

    TEST(CheckVerdictTest, GroupsOfOneRateInTwoRowsOfATimeAreApart)
    {
        CheckVerdict verdict;
        StartInfo start;
        for (const std::string_view path : {CheckGroups::WIDE_PATH, CheckGroups::SLOW_PATH})
        {
            start.groups.push_back(GroupInfo{.path = std::string{path},
                                             .naturalHz = CheckGroups::SLOW_HZ,
                                             .appliedHz = CheckGroups::SLOW_HZ,
                                             .channels = {ChannelInfo{}}});
        }
        ASSERT_EQ(verdict.open(start), AbsTelemetryWriter::WriteResult::OK);
        verdict.onConfig(1,
                         std::array<std::uint16_t, 2>{CheckGroups::SLOW_HZ, CheckGroups::SLOW_HZ});
        GroundRow wide;
        wide.config = 1;
        wide.samples[0] = {expectedCount(CheckGroups::WIDE_PATH, 0, 0)};
        GroundRow slow;
        slow.config = 1;
        slow.samples[1] = {expectedCount(CheckGroups::SLOW_PATH, 0, 0)};
        ASSERT_EQ(verdict.write(wide), AbsTelemetryWriter::WriteResult::OK);
        ASSERT_EQ(verdict.write(slow), AbsTelemetryWriter::WriteResult::OK);

        EXPECT_EQ(verdict.report().apart, 1U);
    }

    TEST_F(CheckScenarioTest, TheScenarioPasses)
    {
        for (const CheckPhase &phase : checkPhases(true))
        {
            play(phase);
        }
        finish();

        const CheckVerdict::Report report = m_verdict.report();
        EXPECT_TRUE(report.passed) << describe(report);
        EXPECT_GT(report.rows, 0U);
        // The long cut lost samples: the rows tell each one, and no other is missing
        EXPECT_GT(report.lost, 0U);
        EXPECT_EQ(report.lost, m_telemetry.stats().samplesLost);
        EXPECT_EQ(report.missing, report.lost);
    }

    TEST_F(TamperedScenarioTest, AWrongValueFails)
    {
        play(checkPhases(true).front());
        finish();

        const CheckVerdict::Report report = m_verdict.report();
        EXPECT_EQ(report.wrongValues, 1U) << describe(report);
        EXPECT_FALSE(report.passed);
    }

} // namespace
} // namespace quadrille::telemetry
