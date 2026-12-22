#include "sim/services/step_active_object.hpp"

#include <gtest/gtest.h>

#include <act_ao/abs_active_object_handler.hpp>

#include <cstddef>
#include <functional>
#include <thread>
#include <vector>

namespace quadrille::sim
{
namespace
{

    /** @brief The messages the queue of these tests holds */
    constexpr std::size_t CAPACITY = 3;

    /** @brief A handler that keeps every message, in order */
    class RecordingHandler final : public act::ao::AbsActiveObjectHandler<int>
    {
      public:
        void onStart() override
        {
            ++starts;
            handledAtStart = handled.size();
        }

        void handle(const int &msg) override
        {
            handled.push_back(msg);
            if (duringCall)
            {
                duringCall(msg);
            }
        }

        int starts{0};                       ///< How many times onStart() was called
        std::size_t handledAtStart{0};       ///< The messages handled before the last onStart()
        std::vector<int> handled;            ///< The messages, in order
        std::function<void(int)> duringCall; ///< What a test does in each call
    };

    class StepActiveObjectTest : public testing::Test
    {
      protected:
        RecordingHandler m_handler;
        StepActiveObject<int, CAPACITY> m_events;
    };

    TEST_F(StepActiveObjectTest, HandlesInTheOrderOfThePosts)
    {
        m_events.start(m_handler);
        ASSERT_TRUE(m_events.postEvent(1));
        ASSERT_TRUE(m_events.postEvent(2));
        EXPECT_TRUE(m_handler.handled.empty());

        EXPECT_TRUE(m_events.runUntilIdle());

        EXPECT_EQ(m_handler.handled, (std::vector<int>{1, 2}));
        EXPECT_FALSE(m_events.runUntilIdle());
    }

    TEST_F(StepActiveObjectTest, StartsTheHandlerOnceBeforeTheFirstMessage)
    {
        // Accepted before the start, as by an ActiveObject: the init() of a manager posts.
        ASSERT_TRUE(m_events.postEvent(1));
        m_events.start(m_handler);
        EXPECT_EQ(m_handler.starts, 0);

        m_events.runUntilIdle();
        m_events.runUntilIdle();

        EXPECT_EQ(m_handler.starts, 1);
        EXPECT_EQ(m_handler.handledAtStart, 0U);
        EXPECT_EQ(m_handler.handled, (std::vector<int>{1}));
    }

    TEST_F(StepActiveObjectTest, StartsTheHandlerWithNoMessageToo)
    {
        m_events.start(m_handler);

        EXPECT_FALSE(m_events.runUntilIdle());

        EXPECT_EQ(m_handler.starts, 1);
    }

    TEST_F(StepActiveObjectTest, APostOfTheHandlerIsHandledInTheSameRun)
    {
        constexpr int last = 5;
        m_events.start(m_handler);
        m_handler.duringCall = [this](int msg) {
            if (msg < last)
            {
                EXPECT_TRUE(m_events.postEvent(msg + 1));
            }
        };
        ASSERT_TRUE(m_events.postEvent(1));

        m_events.runUntilIdle();

        EXPECT_EQ(m_handler.handled, (std::vector<int>{1, 2, 3, 4, 5}));
    }

    TEST_F(StepActiveObjectTest, RefusesAndCountsBeyondTheCapacity)
    {
        m_events.start(m_handler);
        ASSERT_TRUE(m_events.postEvent(1));
        ASSERT_TRUE(m_events.postEvent(2));
        ASSERT_TRUE(m_events.postEvent(3));

        EXPECT_FALSE(m_events.postEvent(4));

        EXPECT_EQ(m_events.refusedCount(), 1U);
        m_events.runUntilIdle();
        EXPECT_EQ(m_handler.handled, (std::vector<int>{1, 2, 3}));
        EXPECT_TRUE(m_events.postEvent(5));
    }

    TEST_F(StepActiveObjectTest, TheMessageHandledCountsInTheCapacity)
    {
        m_events.start(m_handler);
        std::vector<bool> accepted;
        m_handler.duringCall = [this, &accepted](int msg) {
            if (msg == 1)
            {
                accepted = {m_events.postEvent(2), m_events.postEvent(3), m_events.postEvent(4)};
            }
        };
        ASSERT_TRUE(m_events.postEvent(1));

        m_events.runUntilIdle();

        EXPECT_EQ(accepted, (std::vector<bool>{true, true, false}));
    }

    TEST_F(StepActiveObjectTest, APostOfAnotherThreadWaitsForTheRun)
    {
        m_events.start(m_handler);

        std::thread{[this] { EXPECT_TRUE(m_events.postEvent(1)); }}.join();
        EXPECT_TRUE(m_handler.handled.empty());

        m_events.runUntilIdle();
        EXPECT_EQ(m_handler.handled, (std::vector<int>{1}));
    }

    TEST_F(StepActiveObjectTest, EachPostAcceptedFromAnotherThreadIsHandledOnceInOrder)
    {
        constexpr int posts = 100'000;
        m_events.start(m_handler);
        std::vector<int> accepted;
        std::thread poster{[this, &accepted] {
            for (int k = 0; k < posts; ++k)
            {
                if (m_events.postEvent(k))
                {
                    accepted.push_back(k);
                }
            }
        }};

        while (m_events.refusedCount() + m_handler.handled.size() < posts)
        {
            m_events.runUntilIdle();
        }
        poster.join();
        m_events.runUntilIdle();

        EXPECT_FALSE(accepted.empty());
        EXPECT_EQ(m_handler.handled, accepted);
    }

} // namespace
} // namespace quadrille::sim
