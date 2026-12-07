#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/**
 * @brief Draw a number at random, for the start number of a node
 * @note From the random device of the OS; when it fails, from the system clock, which differs
 *       from one start to the next all the same. Callable from any thread.
 * @return A number, each of its 64 bits drawn at random
 */
[[nodiscard]] std::uint64_t drawRandomNumber();

} // namespace quadrille::datalink
