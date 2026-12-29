#include "uart/services/send_queue.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace quadrille::uart
{
namespace
{
    using Bytes = std::vector<std::uint8_t>;

    constexpr std::size_t RING_SIZE = 8;
    constexpr std::uint8_t ROUNDS = 50;

    /** @brief A queue over a ring of RING_SIZE bytes, sent as a DMA would */
    struct Rig
    {
        std::array<std::uint8_t, RING_SIZE> ring{};
        SendQueue queue{ring};

        /** @brief Sends the next run; empty when none is queued */
        Bytes sendOne()
        {
            const auto run = queue.run();
            Bytes sent{run.begin(), run.end()};
            queue.runSent(sent.size());
            return sent;
        }

        Bytes sendAll()
        {
            Bytes sent;
            while (!queue.run().empty())
            {
                const Bytes run = sendOne();
                sent.insert(sent.end(), run.begin(), run.end());
            }
            return sent;
        }
    };

    TEST(SendQueue, SendsARunInPlaceBetweenTheBytesCopiedAroundIt)
    {
        Rig rig;
        const Bytes block{10, 11, 12};
        ASSERT_TRUE(rig.queue.push(Bytes{1, 2}));
        ASSERT_TRUE(rig.queue.pushInPlace(Bytes{3}, block));
        ASSERT_TRUE(rig.queue.push(Bytes{4, 5}));

        EXPECT_EQ(rig.sendOne(), (Bytes{1, 2, 3}));
        EXPECT_EQ(rig.queue.run().data(), block.data()) << "sent from its place, not copied";
        EXPECT_EQ(rig.sendOne(), block);
        EXPECT_EQ(rig.sendOne(), (Bytes{4, 5}));
        EXPECT_TRUE(rig.queue.run().empty());
    }

    TEST(SendQueue, KeepsTheOrderWhenTheRingWraps)
    {
        Rig rig;
        const Bytes block{100, 101};
        for (std::uint8_t i = 0; i < ROUNDS; ++i)
        {
            ASSERT_TRUE(rig.queue.pushInPlace(Bytes{i, i, i}, block));
            ASSERT_TRUE(rig.queue.push(Bytes{i}));
            ASSERT_TRUE(rig.queue.pushInPlace(Bytes{i, i}, block));
            EXPECT_EQ(rig.sendAll(), (Bytes{i, i, i, 100, 101, i, i, i, 100, 101}));
        }
    }

    TEST(SendQueue, SendsRunsInPlaceOneAfterTheOther)
    {
        Rig rig;
        const Bytes first{1, 2};
        const Bytes second{3};
        ASSERT_TRUE(rig.queue.pushInPlace({}, first));
        ASSERT_TRUE(rig.queue.pushInPlace({}, second));
        EXPECT_EQ(rig.sendAll(), (Bytes{1, 2, 3}));
    }

    TEST(SendQueue, KeepsTheBytesQueuedWhileARunIsSent)
    {
        Rig rig;
        ASSERT_TRUE(rig.queue.push(Bytes{1, 2}));
        const std::size_t sending = rig.queue.run().size();
        ASSERT_TRUE(rig.queue.push(Bytes{3}));
        rig.queue.runSent(sending);
        EXPECT_EQ(rig.sendAll(), (Bytes{3}));
    }

    TEST(SendQueue, TakesAllOrNone)
    {
        Rig rig;
        const Bytes block{1};
        EXPECT_FALSE(rig.queue.pushInPlace(Bytes(9), block)) << "no room for the head";
        EXPECT_TRUE(rig.queue.run().empty());
        for (std::size_t i = 0; i < SendQueue::MAX_IN_PLACE; ++i)
        {
            ASSERT_TRUE(rig.queue.pushInPlace({}, block));
        }
        EXPECT_FALSE(rig.queue.pushInPlace(Bytes{7}, block)) << "too many runs";
        EXPECT_EQ(rig.sendAll(), Bytes(SendQueue::MAX_IN_PLACE, 1)) << "nor its head";
    }

    TEST(SendQueue, ForgetsEverythingWhenCleared)
    {
        Rig rig;
        const Bytes block{1};
        ASSERT_TRUE(rig.queue.pushInPlace(Bytes{2}, block));
        rig.queue.clear();
        EXPECT_TRUE(rig.queue.run().empty());
        ASSERT_TRUE(rig.queue.pushInPlace(Bytes{3}, block));
        EXPECT_EQ(rig.sendAll(), (Bytes{3, 1}));
    }

} // namespace
} // namespace quadrille::uart
