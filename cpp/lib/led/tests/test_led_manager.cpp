#include "led/services/led_manager.hpp"
#include "led/types/led_event.hpp"
#include "led/types/led_sequence.hpp"
#include "recording_led_backend.hpp"

#include <act_ao/abs_active_object_handler.hpp>
#include <act_ao/manual_active_object.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <functional>
#include <string>
#include <utility>

namespace quadrille::led
{
namespace
{

    /** @brief The time of a character of what the LED shows: the times of the sequences are pinned
     *         by these strings, not read from the constants */
    constexpr std::chrono::milliseconds CELL{50};

    /** @brief The LED off for the pause of a group, 1 s */
    const std::string PAUSE_CELLS(20, '.');

    /** @brief The handler of the object of led, whose thread is stopped once, just before it frees
     *         the place of the event it has handled */
    class LateHandler final : public act::ao::AbsActiveObjectHandler<LedEvent>
    {
      public:
        /**
         * @brief Constructor
         * @param manager What handles the events; must outlive the handler
         * @param meanwhile What happens while the thread is stopped, after the first event
         */
        LateHandler(LedManager &manager, std::function<void()> meanwhile)
            : m_manager(manager),
              m_meanwhile(std::move(meanwhile))
        {
        }

        void handle(const LedEvent &event) override
        {
            m_manager.handle(event);
            if (m_meanwhile)
            {
                std::exchange(m_meanwhile, nullptr)();
            }
        }

      private:
        LedManager &m_manager;
        std::function<void()> m_meanwhile;
    };

    /** @brief led over a LED that the test looks at, and a clock that it moves */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class LedManagerTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_manager.init());
            m_events.start(m_manager);
        }

        /** @brief Ask for a sequence, and let the thread take it */
        void play(LedSequence sequence)
        {
            m_manager.play(sequence);
            m_events.runUntilIdle();
        }

        /** @return What the LED shows from now on: a character for each cell, # when it is on */
        std::string shown(std::size_t cells)
        {
            std::string cellsShown;
            for (std::size_t k = 0; k < cells; ++k)
            {
                cellsShown += m_backend.isOn ? '#' : '.';
                m_clock.advance(CELL);
                m_events.runUntilIdle();
            }
            return cellsShown;
        }

        act::timer::ManualTimerManager m_clock;
        act::ao::ManualActiveObject<LedEvent> m_events{LedManager::QUEUE_CAPACITY};
        RecordingLedBackend m_backend;
        LedManager m_manager{{.system = m_clock, .logical = m_clock}, m_events, m_backend};
    };

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the counts of
    // cells are the cases themselves, each read where it is used

    TEST_F(LedManagerTest, IsOffUntilTheFirstSequence)
    {
        EXPECT_TRUE(m_backend.isStarted);
        EXPECT_EQ(shown(40), std::string(40, '.'));
    }

    TEST_F(LedManagerTest, PlaysEachSequenceAgainAndAgain)
    {
        const std::array<std::pair<LedSequence, std::string>, 5> cases{{
            {LedSequence::ONE_FLASH, "##" + PAUSE_CELLS},
            {LedSequence::TWO_FLASHES, "##....##" + PAUSE_CELLS},
            {LedSequence::THREE_FLASHES, "##....##....##" + PAUSE_CELLS},
            {LedSequence::FOUR_FLASHES, "##....##....##....##" + PAUSE_CELLS},
            {LedSequence::FAST_FLASHES, "#.."},
        }};
        for (const auto &[sequence, period] : cases)
        {
            SCOPED_TRACE(period);
            play(sequence);
            for (int k = 0; k < 3; ++k)
            {
                EXPECT_EQ(shown(period.size()), period) << "period " << k;
            }
        }
    }

    TEST_F(LedManagerTest, ANewSequenceStartsAtOnceFromItsBeginning)
    {
        play(LedSequence::FOUR_FLASHES);
        EXPECT_EQ(shown(7), "##....#");

        play(LedSequence::TWO_FLASHES);

        EXPECT_EQ(shown(28), "##....##" + PAUSE_CELLS);
    }

    TEST_F(LedManagerTest, TheSequenceThatPlaysIsNotStartedAgain)
    {
        play(LedSequence::TWO_FLASHES);
        EXPECT_EQ(shown(5), "##...");

        play(LedSequence::TWO_FLASHES);

        EXPECT_EQ(shown(23), ".##" + PAUSE_CELLS);
    }

    TEST_F(LedManagerTest, TheLastOfManyIsPlayed)
    {
        // The thread does not run meanwhile.
        for (int k = 0; k < 1000; ++k)
        {
            m_manager.play(LedSequence::ONE_FLASH);
            m_manager.play(LedSequence::FOUR_FLASHES);
        }
        EXPECT_EQ(m_events.refusedCount(), 0U);
        m_events.runUntilIdle();

        EXPECT_EQ(shown(40), "##....##....##....##" + PAUSE_CELLS);
    }

    TEST_F(LedManagerTest, AStepDueOfTheSequenceBeforeIsDropped)
    {
        play(LedSequence::ONE_FLASH);
        m_manager.play(LedSequence::FAST_FLASHES);
        // The flash of the first one ends before the thread takes the change.
        m_clock.advance(std::chrono::milliseconds{100});
        m_events.runUntilIdle();

        EXPECT_EQ(shown(6), "#..#..");
    }

    TEST_F(LedManagerTest, AThreadLateByWholeStepsNeverFillsTheQueue)
    {
        constexpr std::chrono::milliseconds FLASH_TIME{100};
        play(LedSequence::ONE_FLASH);
        // While a change is handled, the state changes again and the step that ran ends.
        m_backend.atNextSet = [this, FLASH_TIME] {
            m_manager.play(LedSequence::THREE_FLASHES);
            m_clock.advance(FLASH_TIME);
        };
        m_manager.play(LedSequence::TWO_FLASHES);
        m_events.runOne();
        // The thread is late by the step that this change started.
        m_clock.advance(FLASH_TIME);
        // The same again at the next change, whose event holds its place until it is handled.
        m_backend.atNextSet = [this] { m_manager.play(LedSequence::FOUR_FLASHES); };
        LateHandler late{m_manager, [this, FLASH_TIME] { m_clock.advance(FLASH_TIME); }};
        m_events.start(late);
        m_events.runOne();
        EXPECT_EQ(m_events.refusedCount(), 0U);

        m_events.runUntilIdle();
        EXPECT_EQ(shown(40), "##....##....##....##" + PAUSE_CELLS);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::led
