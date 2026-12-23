#include "bench_keys.hpp"

#include <gtest/gtest.h>

#include <string>
#include <string_view>
#include <vector>

namespace quadrille::esc
{

// NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the turns, a
// millisecond each at the bench

namespace
{

    using Action = BenchKeys::Action;

    /** The keys of the tests of a bench */
    constexpr std::string_view TEST_KEYS{"srkc"};

    /** The turns with no key that let the next one start a test, whatever came before */
    constexpr int LONG_REST{2000};

    /** The number of values of a byte */
    constexpr int BYTES{256};

    /** What a key starts */
    std::string starts(char key)
    {
        return std::string{"starts "} + key;
    }

    /** A bench whose tests are only a flag: it follows the answers, and runs no motor */
    class Bench
    {
      public:
        /** A turn with these keys; what it did, in a word */
        std::string turnWith(std::string_view keys)
        {
            for (const char key : keys)
            {
                m_keys.take(key);
            }
            const BenchKeys::Answer answer = m_keys.endTurn(m_isTestRunning);
            switch (answer.action)
            {
                case Action::NONE:
                    return "nothing";
                case Action::STOP:
                    m_isTestRunning = false;
                    return "stops";
                case Action::START:
                    m_isTestRunning = true;
                    return starts(answer.key);
                case Action::TELL_IGNORED:
                    return "ignored";
            }
            return "no answer";
        }

        /** Turns with no key, each of which is to do nothing */
        void turnsWithNoKey(int turns)
        {
            for (int turn = 0; turn < turns; ++turn)
            {
                ASSERT_EQ(turnWith(""), "nothing") << "in the turn " << turn;
            }
        }

        /** A turn with these keys, some turns after the last one, with no key in between */
        std::string turnLater(int turns, std::string_view keys)
        {
            turnsWithNoKey(turns - 1);
            return turnWith(keys);
        }

        /** Hold a key down, which repeats each 30 turns for 5000; what it did, but for nothing */
        std::vector<std::string> holdDown(char key)
        {
            std::vector<std::string> done;
            for (int turn = 0; turn < 5000; turn += 30)
            {
                const std::string did = turnWith(std::string{key});
                if (did != "nothing")
                {
                    done.push_back(did);
                }
                turnsWithNoKey(29);
            }
            return done;
        }

        /** Start the test of a key, after a long rest */
        void start(char key)
        {
            ASSERT_EQ(turnLater(LONG_REST, std::string{key}), starts(key));
        }

        /** The turn in which the test that runs ends by itself, with no key */
        void endByItself()
        {
            ASSERT_EQ(turnWith(""), "nothing");
            m_isTestRunning = false;
        }

        [[nodiscard]] bool isTestRunning() const
        {
            return m_isTestRunning;
        }

      private:
        BenchKeys m_keys{TEST_KEYS};
        bool m_isTestRunning{false};
    };

    /** Expect the key of a test to start nothing 999 turns after the last turn of a bench, and its
     *  test 1000 turns after */
    void expectAThousandTurnsAfter(const Bench &last)
    {
        Bench early = last;
        EXPECT_EQ(early.turnLater(999, "s"), "ignored");

        Bench bench = last;
        EXPECT_EQ(bench.turnLater(1000, "s"), "starts s");
    }

    /** Whether a key is that of a test */
    bool isTestKey(char key)
    {
        return TEST_KEYS.find(key) != std::string_view::npos;
    }

} // namespace

TEST(BenchKeysTest, NoKeyDoesNothing)
{
    Bench bench;
    bench.turnsWithNoKey(5000);
    bench.start('s');
    bench.turnsWithNoKey(5000);
    EXPECT_TRUE(bench.isTestRunning());
}

TEST(BenchKeysTest, AnyByteStopsTheTestThatRuns)
{
    for (int byte = 0; byte < BYTES; ++byte)
    {
        SCOPED_TRACE(byte);
        Bench bench;
        bench.start('r');
        EXPECT_EQ(bench.turnLater(10, std::string{static_cast<char>(byte)}), "stops");
    }
}

TEST(BenchKeysTest, SeveralKeysStopTheTestThatRunsAndStartNothing)
{
    for (const std::string_view keys : {"\n", "\r\n", "s\n", "ss", "xs", "sx", "srkc", "break\n"})
    {
        SCOPED_TRACE(keys);
        Bench bench;
        bench.start('r');
        EXPECT_EQ(bench.turnWith(keys), "stops");
        bench.turnsWithNoKey(LONG_REST);
    }
}

TEST(BenchKeysTest, ATestStartsOnlyByItsKey)
{
    for (int byte = 0; byte < BYTES; ++byte)
    {
        SCOPED_TRACE(byte);
        const char key = static_cast<char>(byte);
        Bench bench;
        EXPECT_EQ(bench.turnLater(LONG_REST, std::string{key}),
                  isTestKey(key) ? starts(key) : "nothing");
    }
}

TEST(BenchKeysTest, ATestStartsByItsKeyAloneInItsTurn)
{
    for (const std::string_view keys : {"sr", "rs", "ss", "sx", "xs", "s\nr", "\nxr\n", "s\x03"})
    {
        SCOPED_TRACE(keys);
        Bench bench;
        EXPECT_EQ(bench.turnLater(LONG_REST, keys), "ignored");
    }
}

TEST(BenchKeysTest, TheEndsOfLineOfItsTurnDoNotHoldATest)
{
    for (const std::string_view keys : {"s\n", "s\r", "s\r\n", "\ns", "\r\ns", "\ns\n\n"})
    {
        SCOPED_TRACE(keys);
        Bench bench;
        EXPECT_EQ(bench.turnLater(LONG_REST, keys), "starts s");
        bench.turnsWithNoKey(10);
        EXPECT_TRUE(bench.isTestRunning());
    }
}

TEST(BenchKeysTest, ATestStartsAThousandTurnsAfterTheStartOfTheProgram)
{
    Bench early;
    early.turnsWithNoKey(999);
    EXPECT_EQ(early.turnWith("s"), "ignored");

    Bench bench;
    bench.turnsWithNoKey(1000);
    EXPECT_EQ(bench.turnWith("s"), "starts s");
}

TEST(BenchKeysTest, ATestStartsAThousandTurnsAfterAStop)
{
    // The key that stops is one of a test, an end of line, or any other
    for (const std::string_view stop : {"s", "\n", " "})
    {
        SCOPED_TRACE(stop);
        Bench bench;
        bench.start('r');
        EXPECT_EQ(bench.turnWith(stop), "stops");
        expectAThousandTurnsAfter(bench);
    }
}

TEST(BenchKeysTest, ATestStartsAThousandTurnsAfterTheEndOfOneByItself)
{
    Bench bench;
    bench.start('r');
    // Longer than the turns waited for: they are counted from its end
    bench.turnsWithNoKey(LONG_REST);
    bench.endByItself();
    expectAThousandTurnsAfter(bench);
}

TEST(BenchKeysTest, AnyOtherKeyAtRestStartsTheThousandTurnsAgain)
{
    for (int byte = 0; byte < BYTES; ++byte)
    {
        const char key = static_cast<char>(byte);
        if (isTestKey(key))
        {
            continue; // Alone after a rest, it starts its test
        }
        SCOPED_TRACE(byte);
        Bench bench;
        EXPECT_EQ(bench.turnLater(LONG_REST, std::string{key}), "nothing");
        expectAThousandTurnsAfter(bench);
    }
}

TEST(BenchKeysTest, AnIgnoredKeyOfATestStartsTheThousandTurnsAgain)
{
    Bench early;
    EXPECT_EQ(early.turnLater(500, "s"), "ignored");
    EXPECT_EQ(early.turnLater(999, "s"), "nothing");

    Bench bench;
    EXPECT_EQ(bench.turnLater(500, "s"), "ignored");
    EXPECT_EQ(bench.turnLater(1000, "s"), "starts s");
}

TEST(BenchKeysTest, AnIgnoredKeyIsToldOncePerRest)
{
    Bench bench;
    EXPECT_EQ(bench.turnLater(10, "s"), "ignored");
    EXPECT_EQ(bench.turnLater(10, "r"), "nothing");
    EXPECT_EQ(bench.turnLater(LONG_REST, "sr"), "nothing");

    // The rest after a stop by a key, then after the end of a test by itself
    bench.start('s');
    EXPECT_EQ(bench.turnWith("s"), "stops");
    EXPECT_EQ(bench.turnWith("s"), "ignored");
    EXPECT_EQ(bench.turnWith("s"), "nothing");

    bench.start('s');
    bench.endByItself();
    EXPECT_EQ(bench.turnWith("s"), "ignored");
    EXPECT_EQ(bench.turnWith("s"), "nothing");
}

TEST(BenchKeysTest, AKeyHeldDownStartsNothing)
{
    using Done = std::vector<std::string>;
    for (const char key : TEST_KEYS)
    {
        SCOPED_TRACE(key);
        Bench turning;
        turning.start('r');
        EXPECT_EQ(turning.holdDown(key), (Done{"stops", "ignored"}));

        // At rest, the key pressed starts its test, and its first repeat stops it
        Bench resting;
        resting.turnsWithNoKey(LONG_REST);
        EXPECT_EQ(resting.holdDown(key), (Done{starts(key), "stops", "ignored"}));
    }
}

TEST(BenchKeysTest, AWordSplitOverTwoTurnsStartsNothingAfterItsStop)
{
    // The second turn has the key of a test alone
    Bench bench;
    bench.start('c');
    EXPECT_EQ(bench.turnWith("brea"), "stops");
    EXPECT_EQ(bench.turnWith("k"), "ignored");
    bench.turnsWithNoKey(LONG_REST);
    EXPECT_FALSE(bench.isTestRunning());
}

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace quadrille::esc
