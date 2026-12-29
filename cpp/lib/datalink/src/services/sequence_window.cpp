#include "datalink/services/sequence_window.hpp"

#include <bit>
#include <cstdint>

namespace quadrille::datalink
{

SequenceWindow::Place SequenceWindow::placeOf(std::int64_t ahead) const
{
    if (ahead >= std::int64_t{SIZE})
    {
        return Place::TOO_FAR;
    }
    const bool isKnown =
        ahead < 0 || (ahead > 0 && ((m_above >> static_cast<unsigned>(ahead - 1)) & 1U) != 0U);
    return isKnown ? Place::DUPLICATE : Place::NEW;
}

std::uint32_t SequenceWindow::take(std::int64_t ahead)
{
    if (placeOf(ahead) != Place::NEW)
    {
        return 0;
    }
    if (ahead == 0)
    {
        // The first missing one came: it is passed as a number given up is.
        return skip(1).moved;
    }
    m_above |= std::uint64_t{1} << static_cast<unsigned>(ahead - 1);
    return 0;
}

SequenceWindow::Skip SequenceWindow::skip(std::uint32_t count)
{
    if (count == 0)
    {
        return {.moved = 0, .missing = 0};
    }
    if (count >= SIZE)
    {
        const auto came = static_cast<std::uint32_t>(std::popcount(m_above));
        m_above = 0;
        return {.moved = count, .missing = count - came};
    }
    // Bits 0 to count - 2 are the numbers passed, the first missing one apart; bit count - 1 is the
    // number right after them.
    const std::uint64_t passed = m_above & ((std::uint64_t{1} << (count - 1)) - 1U);
    const std::uint32_t missing = count - static_cast<std::uint32_t>(std::popcount(passed));
    m_above >>= count - 1;
    // Never 64, as the last bit stays 0.
    const auto cameRightAfter = static_cast<std::uint32_t>(std::countr_one(m_above));
    m_above >>= cameRightAfter;
    m_above >>= 1U;
    return {.moved = count + cameRightAfter, .missing = missing};
}

std::uint64_t SequenceWindow::above() const
{
    return m_above;
}

} // namespace quadrille::datalink
