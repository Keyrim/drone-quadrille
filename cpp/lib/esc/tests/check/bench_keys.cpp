#include "bench_keys.hpp"

#include <string_view>

namespace quadrille::esc
{

BenchKeys::BenchKeys(std::string_view testKeys)
    : m_testKeys(testKeys)
{
}

void BenchKeys::take(char key)
{
    m_turn.hasKey = true;
    m_turn.count += key == '\r' || key == '\n' ? 0U : 1U;
    if (m_testKeys.find(key) != std::string_view::npos)
    {
        m_turn.testKey = key;
    }
}

BenchKeys::Answer BenchKeys::endTurn(bool isTestRunning)
{
    const Answer answer = answerOfTurn(isTestRunning);
    if (isTestRunning)
    {
        m_isIgnoredTold = false;
    }
    if (isTestRunning || m_turn.hasKey)
    {
        m_quietTurns = 0;
    }
    ++m_quietTurns;
    m_turn = {};
    return answer;
}

BenchKeys::Answer BenchKeys::answerOfTurn(bool isTestRunning)
{
    if (isTestRunning)
    {
        return {.action = m_turn.hasKey ? Action::STOP : Action::NONE};
    }
    if (!m_turn.testKey.has_value())
    {
        return {};
    }
    if (m_turn.count == 1 && m_quietTurns >= QUIET_TURNS)
    {
        return {.action = Action::START, .key = *m_turn.testKey};
    }
    if (m_isIgnoredTold)
    {
        return {};
    }
    m_isIgnoredTold = true;
    return {.action = Action::TELL_IGNORED};
}

} // namespace quadrille::esc
