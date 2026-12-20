#pragma once

#ifdef NDEBUG
#error "these checks need assert active: under NDEBUG the port does not assert, and they pass"
#endif

#include <act_os/critical_section.hpp>

#include <mutex>

namespace quadrille::i2c
{

/**
 * @brief Take a critical section and give it back at once, to check that the caller does not hold
 *        it: the Linux port of act_os asserts when a thread takes a section it holds, which stops
 *        the test
 * @param section The section that must be free
 */
inline void checkFree(act::os::CriticalSection &section)
{
    const std::lock_guard lock{section};
}

} // namespace quadrille::i2c
