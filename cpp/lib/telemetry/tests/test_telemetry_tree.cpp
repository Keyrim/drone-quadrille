#include "capture_log_sink.hpp"
#include "numbered_channels.hpp"
#include "owned_sample.hpp"
#include "recording_sample_sink.hpp"

#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/models/rate_entry.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/services/telemetry_tree.hpp"
#include "telemetry/utilities/telemetry_path.hpp"

#include <act_os/clock.hpp>
#include <act_os/mutex.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the rates,
    // the times and the values of the cases are the data of the tests

    using std::chrono::microseconds;

    constexpr std::uint16_t NATURAL_HZ = 1000;         ///< The natural rate of most groups
    constexpr std::int64_t MS = 1000;                  ///< A millisecond, in microseconds
    constexpr std::int64_t FAR_US = 1'000'000'000'000; ///< A time far from zero

    constexpr std::array<ChannelSpec, 3> XYZ{{{.name = "x", .unit = "m", .scale = 0.01F},
                                              {.name = "y", .unit = "m", .scale = 0.01F},
                                              {.name = "z", .unit = "m", .scale = 0.01F}}};
    constexpr std::array<ChannelSpec, 1> ONE{{{.name = "v", .unit = "", .scale = 0.01F}}};

    act::os::Clock::time_point at(std::int64_t us)
    {
        return act::os::Clock::time_point{microseconds{us}};
    }

    /** @brief Tell if no thread holds a mutex: another thread takes it, then gives it back */
    bool isFree(act::os::Mutex &mutex)
    {
        bool taken = false;
        std::thread other{[&mutex, &taken] {
            taken = mutex.try_lock();
            if (taken)
            {
                mutex.unlock();
            }
        }};
        other.join();
        return taken;
    }

    /** @brief Keeps a group, which is neither copied nor moved, where a vector can hold it */
    struct GroupHolder
    {
        GroupHolder(TelemetryNode &node, const char *name)
            : group(node.createGroup(name, NATURAL_HZ, ONE))
        {
        }

        TelemetryGroup group;
    };

    class TelemetryTreeTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
        }

        /** @brief The times of the samples kept, in microseconds */
        [[nodiscard]] std::vector<std::int64_t> keptTimesUs() const
        {
            std::vector<std::int64_t> times;
            times.reserve(m_sink.samples.size());
            for (const OwnedSample &sample : m_sink.samples)
            {
                times.push_back(sample.time.time_since_epoch().count());
            }
            return times;
        }

        /** @brief The lines logged as an error that tell a refusal */
        [[nodiscard]] std::size_t refusals() const
        {
            std::size_t count = 0;
            for (const std::string &line : m_log.lines)
            {
                if (line.find("refused") != std::string::npos)
                {
                    ++count;
                }
            }
            return count;
        }

        /** @brief Make groups under the root, named g0, g1, ... */
        [[nodiscard]] std::vector<std::unique_ptr<GroupHolder>> makeGroups(std::size_t count)
        {
            std::vector<std::unique_ptr<GroupHolder>> made;
            made.reserve(count);
            m_names.reserve(count);
            for (std::size_t i = 0; i < count; ++i)
            {
                m_names.push_back("g" + std::to_string(i));
                made.push_back(
                    std::make_unique<GroupHolder>(m_tree.root(), m_names.back().c_str()));
            }
            return made;
        }

        std::vector<std::string> m_names; ///< The names of the groups made by makeGroups()
        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        diag::CaptureLogSink m_log;
        diag::DiagManager m_diag{{.system = m_system, .logical = m_logical}, m_log};
        diag::Logger m_logger{m_diag.createLogger("telemetry")};
        RecordingSampleSink m_sink;
        act::os::Mutex m_mutex; ///< The lock of telemetry
        TelemetryTree m_tree{m_logger, m_sink, m_mutex};
    };

    TEST_F(TelemetryTreeTest, ANodeFollowsItsParent)
    {
        TelemetryNode imu = m_tree.root().createNode("imu");
        const TelemetryGroup gyro = imu.createGroup("gyro", NATURAL_HZ, XYZ);
        const TelemetryGroup accel = imu.createGroup("accel", NATURAL_HZ, XYZ);

        const std::array<RateEntry, 1> entries{{{.path = "imu", .hz = 250}}};
        EXPECT_TRUE(m_tree.applyRates(entries).changed);

        EXPECT_EQ(gyro.appliedHz(), 250);
        EXPECT_EQ(accel.appliedHz(), 250);
    }

    TEST_F(TelemetryTreeTest, AChildOverridesItsParent)
    {
        TelemetryNode imu = m_tree.root().createNode("imu");
        const TelemetryGroup gyro = imu.createGroup("gyro", NATURAL_HZ, XYZ);
        const TelemetryGroup accel = imu.createGroup("accel", NATURAL_HZ, XYZ);

        const std::array<RateEntry, 2> entries{
            {{.path = "imu", .hz = 250}, {.path = "imu.accel", .hz = 0}}};
        EXPECT_TRUE(m_tree.applyRates(entries).changed);

        EXPECT_EQ(gyro.appliedHz(), 250);
        EXPECT_EQ(accel.appliedHz(), 0);
    }

    TEST_F(TelemetryTreeTest, PublishTellsWhetherTheSampleWasKept)
    {
        TelemetryGroup group = m_tree.root().createGroup("g", 10, ONE);
        EXPECT_FALSE(group.publish(at(0), {1.0F}));

        const std::array<RateEntry, 1> natural{{{.path = "root", .hz = 10}}};
        EXPECT_TRUE(m_tree.applyRates(natural).changed);
        EXPECT_TRUE(group.publish(at(0), {1.0F}));
        EXPECT_TRUE(group.publish(at(100 * MS), {1.0F}));

        const std::array<RateEntry, 1> slower{{{.path = "root", .hz = 1}}};
        EXPECT_TRUE(m_tree.applyRates(slower).changed);
        EXPECT_TRUE(group.publish(at(1000 * MS), {1.0F}));
        EXPECT_FALSE(group.publish(at(1100 * MS), {1.0F}));
        EXPECT_FALSE(group.publish(at(1900 * MS), {1.0F}));
        EXPECT_TRUE(group.publish(at(2000 * MS), {1.0F}));
    }

    TEST_F(TelemetryTreeTest, TheRootIsOffUnlessSet)
    {
        const TelemetryGroup baro = m_tree.root().createGroup("baro", 100, ONE);

        EXPECT_FALSE(m_tree.applyRates({}).changed);

        EXPECT_EQ(baro.appliedHz(), 0);
    }

    TEST_F(TelemetryTreeTest, TheRootSetsEverything)
    {
        TelemetryNode imu = m_tree.root().createNode("imu");
        const TelemetryGroup gyro = imu.createGroup("gyro", NATURAL_HZ, XYZ);
        const TelemetryGroup baro = m_tree.root().createGroup("baro", 100, ONE);

        const std::array<RateEntry, 1> entries{{{.path = "root", .hz = 50}}};
        EXPECT_TRUE(m_tree.applyRates(entries).changed);

        EXPECT_EQ(gyro.appliedHz(), 50);
        EXPECT_EQ(baro.appliedHz(), 50);
    }

    TEST_F(TelemetryTreeTest, ARateIsCappedAtTheNaturalRate)
    {
        TelemetryNode imu = m_tree.root().createNode("imu");
        const TelemetryGroup gyro = imu.createGroup("gyro", NATURAL_HZ, XYZ);

        const std::array<RateEntry, 1> entries{{{.path = "imu.gyro", .hz = 2000}}};
        EXPECT_TRUE(m_tree.applyRates(entries).changed);

        EXPECT_EQ(gyro.appliedHz(), 1000);
    }

    TEST_F(TelemetryTreeTest, APathNamingNoNodeIsReported)
    {
        TelemetryNode imu = m_tree.root().createNode("imu");
        const TelemetryGroup gyro = imu.createGroup("gyro", NATURAL_HZ, XYZ);

        const std::array<RateEntry, 3> entries{{{.path = "imu.gyros", .hz = 250},
                                                {.path = "imu", .hz = 100},
                                                {.path = "root", .hz = 1}}};
        const TelemetryTree::ApplyOutcome outcome = m_tree.applyRates(entries);

        EXPECT_EQ(outcome.unknown, 0b001U);
        EXPECT_EQ(gyro.appliedHz(), 100);
    }

    TEST_F(TelemetryTreeTest, APrefixIsNotAParent)
    {
        TelemetryNode imu = m_tree.root().createNode("imu");
        const TelemetryGroup gyro = imu.createGroup("gyro", NATURAL_HZ, XYZ);

        const std::array<RateEntry, 1> entries{{{.path = "im", .hz = 250}}};
        const TelemetryTree::ApplyOutcome outcome = m_tree.applyRates(entries);

        EXPECT_EQ(gyro.appliedHz(), 0);
        EXPECT_EQ(outcome.unknown, 0b1U);
        EXPECT_FALSE(pathFollows("imu.gyro", "im"));
        EXPECT_FALSE(pathFollows("imu2.gyro", "imu"));
        EXPECT_TRUE(pathFollows("imu.gyro", "imu"));
        EXPECT_TRUE(pathFollows("imu", "imu"));
        EXPECT_TRUE(pathFollows("imu.gyro", "root"));
    }

    TEST_F(TelemetryTreeTest, ChangedTellsAChangeOnly)
    {
        const TelemetryGroup baro = m_tree.root().createGroup("baro", 100, ONE);
        const std::array<RateEntry, 1> entries{{{.path = "baro", .hz = 50}}};

        EXPECT_TRUE(m_tree.applyRates(entries).changed);
        EXPECT_FALSE(m_tree.applyRates(entries).changed);
    }

    TEST_F(TelemetryTreeTest, NothingIsPublishedBeforeARate)
    {
        TelemetryGroup baro = m_tree.root().createGroup("baro", 100, ONE);

        baro.publish(at(0), {1.0F});
        baro.publish(at(10 * MS), {1.0F});

        EXPECT_TRUE(m_sink.samples.empty());
    }

    TEST_F(TelemetryTreeTest, AtTheNaturalRateEverySampleIsKept)
    {
        TelemetryGroup gyro = m_tree.root().createGroup("gyro", NATURAL_HZ, XYZ);
        const std::array<RateEntry, 1> entries{{{.path = "gyro", .hz = 1000}}};
        ASSERT_TRUE(m_tree.applyRates(entries).changed);

        for (const std::int64_t us : {0L, 900L, 1900L, 2000L})
        {
            gyro.publish(at(us), {0.0F, 0.0F, 0.0F});
        }

        EXPECT_EQ(m_sink.samples.size(), 4U);
    }

    TEST_F(TelemetryTreeTest, BelowTheNaturalRateTheFirstOfEachPeriodIsKept)
    {
        TelemetryGroup gyro = m_tree.root().createGroup("gyro", NATURAL_HZ, XYZ);
        const std::array<RateEntry, 1> entries{{{.path = "gyro", .hz = 250}}};
        ASSERT_TRUE(m_tree.applyRates(entries).changed);

        for (std::int64_t ms = 0; ms <= 11; ++ms)
        {
            gyro.publish(at(ms * MS), {0.0F, 0.0F, 0.0F});
        }

        EXPECT_EQ(keptTimesUs(), (std::vector<std::int64_t>{0, 4 * MS, 8 * MS}));
    }

    TEST_F(TelemetryTreeTest, TwoGroupsAtOneRateKeepTheSameTimes)
    {
        TelemetryGroup first = m_tree.root().createGroup("first", NATURAL_HZ, ONE);
        TelemetryGroup second = m_tree.root().createGroup("second", NATURAL_HZ, ONE);
        const std::array<RateEntry, 1> entries{{{.path = "root", .hz = 100}}};
        ASSERT_TRUE(m_tree.applyRates(entries).changed);

        for (std::int64_t ms = 0; ms < 100; ++ms)
        {
            first.publish(at(ms * MS), {0.0F});
            second.publish(at(ms * MS), {0.0F});
        }

        std::vector<std::int64_t> firstTimes;
        std::vector<std::int64_t> secondTimes;
        for (const OwnedSample &sample : m_sink.samples)
        {
            (sample.group == first.index() ? firstTimes : secondTimes)
                .push_back(sample.time.time_since_epoch().count());
        }
        EXPECT_EQ(firstTimes.size(), 10U);
        EXPECT_EQ(firstTimes, secondTimes);
    }

    TEST_F(TelemetryTreeTest, FiftyHertzKeepsASubsetOfTwoHundredFifty)
    {
        TelemetryGroup slow = m_tree.root().createGroup("slow", NATURAL_HZ, ONE);
        TelemetryGroup fast = m_tree.root().createGroup("fast", NATURAL_HZ, ONE);
        const std::array<RateEntry, 2> entries{
            {{.path = "slow", .hz = 50}, {.path = "fast", .hz = 250}}};
        ASSERT_TRUE(m_tree.applyRates(entries).changed);

        for (std::int64_t ms = 0; ms < 1000; ++ms)
        {
            slow.publish(at(ms * MS), {0.0F});
            fast.publish(at(ms * MS), {0.0F});
        }

        std::vector<std::int64_t> slowTimes;
        std::vector<std::int64_t> fastTimes;
        for (const OwnedSample &sample : m_sink.samples)
        {
            (sample.group == slow.index() ? slowTimes : fastTimes)
                .push_back(sample.time.time_since_epoch().count());
        }
        EXPECT_EQ(slowTimes.size(), 50U);
        EXPECT_EQ(fastTimes.size(), 250U);
        for (const std::int64_t time : slowTimes)
        {
            EXPECT_NE(std::ranges::find(fastTimes, time), fastTimes.end());
        }
    }

    TEST_F(TelemetryTreeTest, TimesFarFromZeroOrNegative)
    {
        TelemetryGroup gyro = m_tree.root().createGroup("gyro", NATURAL_HZ, ONE);
        const std::array<RateEntry, 1> entries{{{.path = "gyro", .hz = 250}}};
        ASSERT_TRUE(m_tree.applyRates(entries).changed);

        for (std::int64_t ms = 0; ms < 12; ++ms)
        {
            gyro.publish(at(FAR_US + (ms * MS)), {0.0F});
        }
        EXPECT_EQ(keptTimesUs(),
                  (std::vector<std::int64_t>{FAR_US, FAR_US + (4 * MS), FAR_US + (8 * MS)}));

        m_sink.samples.clear();
        for (std::int64_t ms = -12; ms < 0; ++ms)
        {
            gyro.publish(at(ms * MS), {0.0F});
        }
        EXPECT_EQ(keptTimesUs(), (std::vector<std::int64_t>{-12 * MS, -8 * MS, -4 * MS}));
    }

    TEST_F(TelemetryTreeTest, ValuesBecomeCounts)
    {
        TelemetryGroup gyro = m_tree.root().createGroup("gyro", NATURAL_HZ, XYZ);
        const std::array<RateEntry, 1> entries{{{.path = "gyro", .hz = 1000}}};
        ASSERT_TRUE(m_tree.applyRates(entries).changed);

        gyro.publish(at(0), {1.23F, -0.5F, 0.0F});

        ASSERT_EQ(m_sink.samples.size(), 1U);
        const OwnedSample &sample = m_sink.samples.front();
        EXPECT_EQ(sample.counts[0], 123);
        EXPECT_EQ(sample.counts[1], -50);
        EXPECT_EQ(sample.counts[2], 0);
        EXPECT_EQ(sample.counts.size(), 3U);
        EXPECT_EQ(sample.group, gyro.index());
    }

    TEST_F(TelemetryTreeTest, AWrongCountOfValuesIsLost)
    {
        TelemetryGroup gyro = m_tree.root().createGroup("gyro", NATURAL_HZ, XYZ);
        const std::array<RateEntry, 1> entries{{{.path = "gyro", .hz = 1000}}};
        ASSERT_TRUE(m_tree.applyRates(entries).changed);

        gyro.publish(at(0), {1.0F, 2.0F});

        EXPECT_TRUE(m_sink.samples.empty());
        EXPECT_EQ(m_sink.lost, 1U);
    }

    TEST_F(TelemetryTreeTest, AGroupPastMaxGroupsIsRefused)
    {
        const std::vector<std::unique_ptr<GroupHolder>> made = makeGroups(MAX_GROUPS);
        ASSERT_EQ(m_tree.groupCount(), MAX_GROUPS);

        TelemetryGroup extra = m_tree.root().createGroup("extra", NATURAL_HZ, ONE);

        EXPECT_FALSE(extra.isValid());
        EXPECT_EQ(m_tree.groupCount(), MAX_GROUPS);
        EXPECT_EQ(refusals(), 1U);
        extra.publish(at(0), {1.0F});
        EXPECT_TRUE(m_sink.samples.empty());
    }

    TEST_F(TelemetryTreeTest, TooManyChannelsAreRefused)
    {
        static constexpr auto NAMES = numberedNames<MAX_CHANNELS + 1>();
        static constexpr auto TOO_MANY = numberedChannels(NAMES, 1.0F);

        const TelemetryGroup tooMany = m_tree.root().createGroup("many", NATURAL_HZ, TOO_MANY);
        const TelemetryGroup none = m_tree.root().createGroup("none", NATURAL_HZ, {});

        EXPECT_FALSE(tooMany.isValid());
        EXPECT_FALSE(none.isValid());
        EXPECT_EQ(refusals(), 2U);
        EXPECT_EQ(m_tree.groupCount(), 0U);
    }

    TEST_F(TelemetryTreeTest, AGroupOfTheMostChannelsIsMade)
    {
        static constexpr auto NAMES = numberedNames<MAX_CHANNELS>();
        static constexpr auto MOST = numberedChannels(NAMES, 0.5F);

        TelemetryGroup group = m_tree.root().createGroup("most", NATURAL_HZ, MOST);
        ASSERT_TRUE(group.isValid());
        const std::array<RateEntry, 1> entries{{{.path = "root", .hz = NATURAL_HZ}}};
        ASSERT_TRUE(m_tree.applyRates(entries).changed);
        std::array<float, MAX_CHANNELS> values{};
        values.back() = 37.0F;

        EXPECT_TRUE(group.publish(at(0), values));

        ASSERT_EQ(m_sink.samples.size(), 1U);
        ASSERT_EQ(m_sink.samples.front().counts.size(), 75U);
        EXPECT_EQ(m_sink.samples.front().counts.back(), 74);
        EXPECT_EQ(refusals(), 0U);
    }

    TEST_F(TelemetryTreeTest, ANameTooLongIsRefused)
    {
        static constexpr std::array<ChannelSpec, 1> LONG_CHANNEL{
            {{.name = "a-name-of-17-char", .unit = "", .scale = 1.0F}}};
        static constexpr std::array<ChannelSpec, 1> LONG_UNIT{
            {{.name = "v", .unit = "unit-of-9", .scale = 1.0F}}};
        // With its group, a path of 33 characters
        TelemetryNode node = m_tree.root().createNode("a-component-with-a-long-name");

        const TelemetryGroup channel = m_tree.root().createGroup("g", NATURAL_HZ, LONG_CHANNEL);
        const TelemetryGroup unit = m_tree.root().createGroup("h", NATURAL_HZ, LONG_UNIT);
        const TelemetryGroup path = node.createGroup("name", NATURAL_HZ, ONE);

        EXPECT_FALSE(channel.isValid());
        EXPECT_FALSE(unit.isValid());
        EXPECT_FALSE(path.isValid());
        EXPECT_EQ(refusals(), 3U);
    }

    TEST_F(TelemetryTreeTest, TextsOfTheirFullSizeAreTaken)
    {
        static constexpr std::array<ChannelSpec, 1> FULL_CHANNEL{
            {{.name = "a-name-of-16-chr", .unit = "unit-of8", .scale = 1.0F}}};
        // With its group, a path of 32 characters
        TelemetryNode node = m_tree.root().createNode("a-component-with-a-long-nam");

        const TelemetryGroup group = node.createGroup("name", NATURAL_HZ, FULL_CHANNEL);

        EXPECT_TRUE(group.isValid());
        EXPECT_EQ(refusals(), 0U);
    }

    TEST_F(TelemetryTreeTest, AnInvalidNameIsRefused)
    {
        static constexpr std::array<ChannelSpec, 1> COMMA_CHANNEL{
            {{.name = "x,y", .unit = "", .scale = 1.0F}}};
        static constexpr std::array<ChannelSpec, 1> UPPER_CHANNEL{
            {{.name = "Imu", .unit = "", .scale = 1.0F}}};
        TelemetryNode dotted = m_tree.root().createNode("a.b");

        const TelemetryGroup comma = m_tree.root().createGroup("g", NATURAL_HZ, COMMA_CHANNEL);
        const TelemetryGroup upper = m_tree.root().createGroup("h", NATURAL_HZ, UPPER_CHANNEL);
        const TelemetryGroup upperGroup = m_tree.root().createGroup("Imu", NATURAL_HZ, ONE);
        const TelemetryGroup underDotted = dotted.createGroup("i", NATURAL_HZ, ONE);
        const TelemetryGroup dottedGroup = m_tree.root().createGroup("a.b", NATURAL_HZ, ONE);

        EXPECT_FALSE(comma.isValid());
        EXPECT_FALSE(upper.isValid());
        EXPECT_FALSE(upperGroup.isValid());
        EXPECT_FALSE(underDotted.isValid());
        EXPECT_FALSE(dottedGroup.isValid());
        EXPECT_EQ(refusals(), 5U);
        EXPECT_TRUE(isValidName("a-b_9"));
        EXPECT_FALSE(isValidName(""));
        EXPECT_TRUE(isValidPath("root"));
        EXPECT_TRUE(isValidPath("imu.gyro"));
        EXPECT_FALSE(isValidPath("imu..gyro"));
        EXPECT_FALSE(isValidPath("imu."));
    }

    TEST_F(TelemetryTreeTest, AUnitWithACommaIsRefused)
    {
        static constexpr std::array<ChannelSpec, 1> COMMA{
            {{.name = "v", .unit = "a,b", .scale = 1.0F}}};
        static constexpr std::array<ChannelSpec, 1> QUOTE{
            {{.name = "v", .unit = "\"", .scale = 1.0F}}};
        static constexpr std::array<ChannelSpec, 1> CONTROL{
            {{.name = "v", .unit = "a\nb", .scale = 1.0F}}};
        static constexpr std::array<ChannelSpec, 1> NON_ASCII{
            {{.name = "v", .unit = "\xC2\xB0", .scale = 1.0F}}};
        static constexpr std::array<ChannelSpec, 1> DEGREES{
            {{.name = "v", .unit = "deg/s", .scale = 1.0F}}};

        const TelemetryGroup comma = m_tree.root().createGroup("a", NATURAL_HZ, COMMA);
        const TelemetryGroup quote = m_tree.root().createGroup("b", NATURAL_HZ, QUOTE);
        const TelemetryGroup control = m_tree.root().createGroup("c", NATURAL_HZ, CONTROL);
        const TelemetryGroup nonAscii = m_tree.root().createGroup("d", NATURAL_HZ, NON_ASCII);
        const TelemetryGroup degrees = m_tree.root().createGroup("e", NATURAL_HZ, DEGREES);

        EXPECT_FALSE(comma.isValid());
        EXPECT_FALSE(quote.isValid());
        EXPECT_FALSE(control.isValid());
        EXPECT_FALSE(nonAscii.isValid());
        EXPECT_TRUE(degrees.isValid());
        EXPECT_EQ(refusals(), 4U);
    }

    TEST_F(TelemetryTreeTest, ABadScaleOrRateIsRefused)
    {
        static constexpr std::array<ChannelSpec, 1> ZERO{
            {{.name = "v", .unit = "", .scale = 0.0F}}};
        static constexpr std::array<ChannelSpec, 1> NEGATIVE{
            {{.name = "v", .unit = "", .scale = -1.0F}}};
        static constexpr std::array<ChannelSpec, 1> NOT_FINITE{
            {{.name = "v", .unit = "", .scale = std::numeric_limits<float>::infinity()}}};

        const TelemetryGroup zero = m_tree.root().createGroup("a", NATURAL_HZ, ZERO);
        const TelemetryGroup negative = m_tree.root().createGroup("b", NATURAL_HZ, NEGATIVE);
        const TelemetryGroup infinite = m_tree.root().createGroup("c", NATURAL_HZ, NOT_FINITE);
        const TelemetryGroup noRate = m_tree.root().createGroup("d", 0, ONE);

        EXPECT_FALSE(zero.isValid());
        EXPECT_FALSE(negative.isValid());
        EXPECT_FALSE(infinite.isValid());
        EXPECT_FALSE(noRate.isValid());
        EXPECT_EQ(refusals(), 4U);
    }

    TEST_F(TelemetryTreeTest, AnOffsetThatIsNotFiniteIsRefused)
    {
        static constexpr std::array<ChannelSpec, 1> INFINITE{
            {{.name = "v",
              .unit = "",
              .scale = 1.0F,
              .offset = std::numeric_limits<float>::infinity()}}};
        static constexpr std::array<ChannelSpec, 1> NOT_A_NUMBER{
            {{.name = "v",
              .unit = "",
              .scale = 1.0F,
              .offset = std::numeric_limits<float>::quiet_NaN()}}};

        const TelemetryGroup infinite = m_tree.root().createGroup("a", NATURAL_HZ, INFINITE);
        const TelemetryGroup notANumber = m_tree.root().createGroup("b", NATURAL_HZ, NOT_A_NUMBER);

        EXPECT_FALSE(infinite.isValid());
        EXPECT_FALSE(notANumber.isValid());
        EXPECT_EQ(refusals(), 2U);
        EXPECT_EQ(std::ranges::count_if(m_log.lines,
                                        [](const std::string &line) {
                                            return line.find("its offset is not finite") !=
                                                   std::string::npos;
                                        }),
                  2);
    }

    TEST_F(TelemetryTreeTest, TheCountsOfAGroupAreCountedFromItsOffset)
    {
        static constexpr std::array<ChannelSpec, 1> PRESSURE{
            {{.name = "p", .unit = "Pa", .scale = 0.5F, .offset = 101325.0F}}};
        TelemetryGroup group = m_tree.root().createGroup("baro", NATURAL_HZ, PRESSURE);
        const std::array<RateEntry, 1> entries{{{.path = "root", .hz = NATURAL_HZ}}};
        ASSERT_TRUE(m_tree.applyRates(entries).changed);

        EXPECT_TRUE(group.publish(at(0), {101324.0F}));

        ASSERT_EQ(m_sink.samples.size(), 1U);
        EXPECT_EQ(m_sink.samples.front().counts, std::vector<std::int16_t>{-2});
    }

    TEST_F(TelemetryTreeTest, AGroupAfterTheFirstConfigIsRefused)
    {
        const TelemetryGroup before = m_tree.root().createGroup("before", NATURAL_HZ, ONE);
        ASSERT_FALSE(m_tree.applyRates({}).changed);

        TelemetryGroup after = m_tree.root().createGroup("after", NATURAL_HZ, ONE);

        EXPECT_TRUE(before.isValid());
        EXPECT_FALSE(after.isValid());
        EXPECT_EQ(refusals(), 1U);
        EXPECT_EQ(m_tree.groupCount(), 1U);
        after.publish(at(0), {1.0F});
        EXPECT_TRUE(m_sink.samples.empty());
    }

    TEST_F(TelemetryTreeTest, PathsAreWritten)
    {
        TelemetryNode imu = m_tree.root().createNode("imu");
        const TelemetryNode bus = imu.createNode("bus");
        const TelemetryGroup gyro = imu.createGroup("gyro", NATURAL_HZ, XYZ);
        const TelemetryGroup baro = m_tree.root().createGroup("baro", NATURAL_HZ, ONE);
        std::array<char, PATH_SIZE + 1> buffer{};

        EXPECT_EQ(gyro.node().path(buffer), "imu.gyro");
        EXPECT_EQ(baro.node().path(buffer), "baro");
        EXPECT_EQ(bus.path(buffer), "imu.bus");
        EXPECT_EQ(m_tree.root().path(buffer), "root");
        EXPECT_STREQ(m_tree.root().name(), "root");
        EXPECT_EQ(m_tree.root().parent(), nullptr);
        EXPECT_EQ(gyro.node().parent(), &imu);
        EXPECT_STREQ(gyro.node().name(), "gyro");
    }

    TEST_F(TelemetryTreeTest, GroupsAreFoundByIndex)
    {
        const TelemetryGroup first = m_tree.root().createGroup("first", NATURAL_HZ, ONE);
        const TelemetryGroup second = m_tree.root().createGroup("second", NATURAL_HZ, XYZ);

        EXPECT_EQ(m_tree.groupCount(), 2U);
        EXPECT_EQ(m_tree.group(0), &first);
        EXPECT_EQ(m_tree.group(1), &second);
        EXPECT_EQ(m_tree.group(2), nullptr);
        EXPECT_EQ(second.index(), 1);
        EXPECT_EQ(second.channels().size(), 3U);
        EXPECT_EQ(second.naturalHz(), NATURAL_HZ);
        EXPECT_TRUE(isFree(m_mutex));
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
