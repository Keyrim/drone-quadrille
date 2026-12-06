#pragma once

#include "diag/services/log_stream.hpp"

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
     * @brief Ignore a value, of a type that LogStream writes: a log compiles the same, stripped or
     *        not
     * @return This stream
     */
    template <typename T>
        requires requires(LogStream &stream, const T &value) { stream << value; }
    [[gnu::always_inline]] NullLogStream &operator<<(const T & /*value*/)
    {
        return *this;
    }
};

} // namespace quadrille::diag
