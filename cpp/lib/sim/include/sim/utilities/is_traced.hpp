#pragma once

#include <cstdint>

namespace quadrille::sim
{

/**
 * @brief Tell whether a debugger holds a process, by the TracerPid of /proc/<pid>/status
 * @param pid The process id
 * @return true when it has a tracer; false when it has none or its status cannot be read
 */
[[nodiscard]] bool isTraced(std::int32_t pid);

} // namespace quadrille::sim
