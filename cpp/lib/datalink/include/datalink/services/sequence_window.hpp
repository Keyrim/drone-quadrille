#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/**
 * @brief Which numbers of a stream came, from its first missing one on: it knows how far a number
 * is from it, not the number, so its owner numbers as it wants
 * @note Pure logic, with no lock.
 */
class SequenceWindow
{
  public:
    /** @brief The numbers followed, the first missing one included */
    static constexpr std::uint32_t SIZE = 64;

    /** @brief Where a number stands in the window */
    enum class Place : std::uint8_t
    {
        NEW,       ///< Had not come, and is followed
        DUPLICATE, ///< Came, or is before the first missing one
        TOO_FAR    ///< SIZE or more after the first missing one
    };

    /** @brief What skip() did */
    struct Skip
    {
        std::uint32_t moved;   ///< How far the first missing number moved
        std::uint32_t missing; ///< Among the numbers passed, those that never came
    };

  public:
    /**
     * @brief Tell where a number stands
     * @param ahead The number, less the first missing one; negative before it
     * @return Where it stands
     */
    [[nodiscard]] Place placeOf(std::int64_t ahead) const;

    /**
     * @brief Record a number that placeOf() says NEW, nothing otherwise
     * @param ahead The number, less the first missing one
     * @return How far the first missing number moved
     */
    std::uint32_t take(std::int64_t ahead);

    /**
     * @brief Give up numbers from the first missing one on; the first missing one then moves over
     *        those that came right after them
     * @param count The numbers given up
     * @return How far the first missing number moved, and the numbers that never came
     */
    Skip skip(std::uint32_t count);

    /**
     * @brief Get what came after the first missing number
     * @return Bit i: the number i + 1 after the first missing one came
     */
    [[nodiscard]] std::uint64_t above() const;

  private:
    /** @brief Bit i: the number i + 1 after the first missing one came; the last bit stays 0 */
    std::uint64_t m_above{};
};

} // namespace quadrille::datalink
