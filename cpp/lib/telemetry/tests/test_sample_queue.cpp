#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/queued_sample.hpp"
#include "telemetry/models/sample_queue_buffers.hpp"
#include "telemetry/services/sample_queue.hpp"

#include <act_os/clock.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <optional>
#include <span>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the times,
    // the groups and the counts of the cases are the data of the tests

    /** @brief The bytes of the queue of most cases, those of the queue of the board */
    constexpr std::size_t QUEUE_SIZE = 1152;

    /** @brief The channels of the samples that fill the queue */
    constexpr std::uint8_t FIVE = 5;

    /** @brief The samples of five channels the queue holds */
    constexpr std::size_t FIT =
        QUEUE_SIZE / (SampleQueue::HEADER_SIZE + (FIVE * sizeof(std::int16_t)));

    act::os::Clock::time_point at(std::int64_t us)
    {
        return act::os::Clock::time_point{std::chrono::microseconds{us}};
    }

    /** @brief Add a sample of the counts given @return Whether it found a place */
    bool add(SampleQueue &queue,
             std::int64_t us,
             std::uint8_t group,
             const std::vector<std::int16_t> &counts)
    {
        const std::span<std::int16_t> place =
            queue.add(at(us), group, static_cast<std::uint8_t>(counts.size()));
        if (place.size() != counts.size())
        {
            return false;
        }
        std::ranges::copy(counts, place.begin());
        return true;
    }

    /** @brief The counts of the sample of five channels of rank `rank` */
    std::vector<std::int16_t> countsOfRank(std::size_t rank)
    {
        const auto base = static_cast<std::int16_t>(rank * FIVE);
        std::vector<std::int16_t> counts(FIVE);
        std::iota(counts.begin(), counts.end(), base);
        return counts;
    }

    /** @brief Fill the queue with the samples of five channels that fit */
    void fill(SampleQueue &queue)
    {
        for (std::size_t rank = 0; rank < FIT; ++rank)
        {
            ASSERT_TRUE(add(queue, static_cast<std::int64_t>(rank), 1, countsOfRank(rank)));
        }
    }

    /** @brief Check the next sample of the queue */
    void expectNext(const SampleQueue &queue,
                    std::size_t &position,
                    std::int64_t us,
                    std::uint8_t group,
                    const std::vector<std::int16_t> &counts)
    {
        const std::optional<QueuedSample> sample = queue.next(position);
        if (!sample.has_value())
        {
            ADD_FAILURE() << "no sample left";
            return;
        }
        EXPECT_EQ(sample->time, at(us));
        EXPECT_EQ(sample->group, group);
        EXPECT_EQ((std::vector<std::int16_t>{sample->counts.begin(), sample->counts.end()}),
                  counts);
    }

    /** @brief The samples of five channels a queue of SIZE bytes takes until it refuses one */
    template <std::size_t SIZE>
    std::size_t fitOf()
    {
        SampleQueueBuffers<SIZE> buffers;
        SampleQueue queue{buffers.storage().first};
        std::size_t samples = 0;
        while (add(queue, 0, 1, countsOfRank(0)))
        {
            ++samples;
        }
        return samples;
    }

    TEST(SampleQueueTest, HoldsWhatItsStorageHolds)
    {
        EXPECT_EQ(fitOf<160>(), 8U); // samples of five channels, 20 bytes each
        EXPECT_EQ(fitOf<1152>(), 57U);
        EXPECT_EQ(fitOf<16384>(), 819U);
    }

    TEST(SampleQueueTest, SamplesOfSeveralSizesComeOutAsTheyWentIn)
    {
        SampleQueueBuffers<QUEUE_SIZE> buffers;
        SampleQueue queue{buffers.storage().first};
        ASSERT_TRUE(add(queue, 1000, 4, {7}));
        ASSERT_TRUE(add(queue, -2000, 0, {1, -2, 3, -32768, 32767}));
        ASSERT_TRUE(add(queue, 3000, 31, {-4, 5, -6}));

        std::size_t position = 0;
        expectNext(queue, position, 1000, 4, {7});
        expectNext(queue, position, -2000, 0, {1, -2, 3, -32768, 32767});
        expectNext(queue, position, 3000, 31, {-4, 5, -6});
        EXPECT_FALSE(queue.next(position).has_value());
    }

    TEST(SampleQueueTest, AFullQueueRefusesAndKeepsWhatItHolds)
    {
        ASSERT_EQ(FIT, 57U);
        SampleQueueBuffers<QUEUE_SIZE> buffers;
        SampleQueue queue{buffers.storage().first};
        fill(queue);

        EXPECT_TRUE(queue.add(at(0), 1, FIVE).empty());

        std::size_t position = 0;
        for (std::size_t rank = 0; rank < FIT; ++rank)
        {
            expectNext(queue, position, static_cast<std::int64_t>(rank), 1, countsOfRank(rank));
        }
        EXPECT_FALSE(queue.next(position).has_value());
    }

    TEST(SampleQueueTest, ASmallSampleFitsAfterALargeOneIsRefused)
    {
        SampleQueueBuffers<QUEUE_SIZE> buffers;
        SampleQueue queue{buffers.storage().first};
        fill(queue);
        ASSERT_TRUE(queue.add(at(0), 1, FIVE).empty());

        ASSERT_TRUE(add(queue, 99, 2, {42}));

        std::size_t position = 0;
        for (std::size_t rank = 0; rank < FIT; ++rank)
        {
            ASSERT_TRUE(queue.next(position).has_value());
        }
        expectNext(queue, position, 99, 2, {42});
        EXPECT_FALSE(queue.next(position).has_value());
    }

    TEST(SampleQueueTest, TheWidestSamplesFit)
    {
        constexpr std::size_t WIDEST_FIT = 7;
        SampleQueueBuffers<QUEUE_SIZE> buffers;
        SampleQueue queue{buffers.storage().first};
        std::vector<std::int16_t> counts(MAX_CHANNELS);
        std::iota(counts.begin(), counts.end(), std::int16_t{-37});
        for (std::size_t rank = 0; rank < WIDEST_FIT; ++rank)
        {
            ASSERT_TRUE(add(queue, static_cast<std::int64_t>(rank), 31, counts));
        }

        EXPECT_FALSE(add(queue, 7, 31, counts));

        std::size_t position = 0;
        for (std::size_t rank = 0; rank < WIDEST_FIT; ++rank)
        {
            expectNext(queue, position, static_cast<std::int64_t>(rank), 31, counts);
        }
        EXPECT_FALSE(queue.next(position).has_value());
    }

    TEST(SampleQueueTest, ClearEmptiesIt)
    {
        SampleQueueBuffers<QUEUE_SIZE> buffers;
        SampleQueue queue{buffers.storage().first};
        fill(queue);

        queue.clear();

        std::size_t position = 0;
        EXPECT_FALSE(queue.next(position).has_value());
        fill(queue);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
