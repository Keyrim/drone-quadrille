#pragma once

#include <cstdint>
#include <optional>
#include <string_view>

namespace quadrille::esc
{

/**
 * @brief The rule of the keys at a bench, where a key starts a test that turns motors
 *
 * Who hits the keyboard to stop a motor must not turn another. So, a turn after the other:
 *
 * - while a test runs, any key stops it, an end of line and the key of a test included;
 * - at rest, a test starts only by its key, alone in its turn but for the ends of line, once
 *   QUIET_TURNS turns have passed with no key. They are counted from the start of the program, from
 *   the turn of the last key, and from the end of a test, by a key or by itself;
 * - any other key at rest, an end of line included, starts these turns again;
 * - a key of a test that starts nothing is told, the first one of each rest only.
 *
 * @note Pure: it reads no key, logs nothing and has no clock. Its caller calls endTurn() at each
 *       turn, with a key or not, and does what the answer asks.
 */
class BenchKeys
{
  public:
    /** @brief The turns at rest with no key before the key of a test is taken: a second, with a
     *         turn each millisecond */
    static constexpr std::uint32_t QUIET_TURNS = 1000;

    /** @brief What the keys of a turn ask */
    enum class Action : std::uint8_t
    {
        NONE,        ///< Nothing
        STOP,        ///< Stop the test that runs
        START,       ///< Start the test of the key
        TELL_IGNORED ///< Start nothing, and tell that the key of a test is ignored
    };

    /** @brief The answer to the keys of a turn */
    struct Answer
    {
        Action action{Action::NONE}; ///< What they ask
        char key{'\0'};              ///< The key of the test to start; for START only
    };

  public:
    /**
     * @brief Constructor
     * @param testKeys The keys that start a test, no end of line among them; the text must outlive
     *        this object
     */
    explicit BenchKeys(std::string_view testKeys);

    /**
     * @brief Take a key received since the last endTurn(), whatever it is
     * @param key The key, a byte
     */
    void take(char key);

    /**
     * @brief End a turn: answer the keys taken in it, and count it
     * @param isTestRunning Whether a test runs as the keys are answered
     * @return What the keys ask, to do in this turn
     */
    [[nodiscard]] Answer endTurn(bool isTestRunning);

  private:
    /** @brief The keys taken in a turn */
    struct TurnKeys
    {
        bool hasKey{false};          ///< Whether there is one, an end of line included
        std::uint32_t count{0};      ///< How many, the ends of line left out
        std::optional<char> testKey; ///< The last one that starts a test, if any
    };

    /** @brief The answer to the keys of the turn; notes when one is told ignored */
    [[nodiscard]] Answer answerOfTurn(bool isTestRunning);

  private:
    std::string_view m_testKeys;
    TurnKeys m_turn;
    std::uint32_t m_quietTurns{0}; ///< The turns since the last key or the last turn of a test
    bool m_isIgnoredTold{false};   ///< Whether a key of a test was told ignored, in this rest
};

} // namespace quadrille::esc
