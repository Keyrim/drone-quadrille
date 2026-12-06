#pragma once

namespace quadrille::diag
{

/**
 * @brief The log of a level below the minimum compiled: does nothing, and the compiler removes
 *        it with its text
 */
class NullLogStream
{
  public:
    /**
     * @brief Ignore a value
     * @return This stream
     */
    template <typename T>
    [[gnu::always_inline]] NullLogStream &operator<<(const T & /*value*/)
    {
        return *this;
    }
};

} // namespace quadrille::diag
