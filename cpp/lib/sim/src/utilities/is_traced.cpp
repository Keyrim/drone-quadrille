#include "sim/utilities/is_traced.hpp"

#include <cstdint>
#include <fstream>
#include <string>
#include <string_view>

namespace quadrille::sim
{

bool isTraced(std::int32_t pid)
{
    constexpr std::string_view FIELD = "TracerPid:";
    // A stream throws nothing: a file that cannot be read gives no line.
    std::ifstream status{"/proc/" + std::to_string(pid) + "/status"};
    std::string line;
    while (std::getline(status, line))
    {
        if (line.starts_with(FIELD))
        {
            // 0 says that there is no tracer.
            return line.find_first_of("123456789", FIELD.size()) != std::string::npos;
        }
    }
    return false;
}

} // namespace quadrille::sim
