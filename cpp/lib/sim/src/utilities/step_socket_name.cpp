#include "sim/utilities/step_socket_name.hpp"

#include <cstdlib>
#include <string>
#include <string_view>

namespace quadrille::sim
{

std::string stepSocketNameOf(std::string_view drone)
{
    // getenv() races only with a change of the environment, which the programs do not make.
    const char *partition = std::getenv("GZ_PARTITION"); // NOLINT(concurrency-mt-unsafe)
    std::string name{"quadrille-sim/"};
    if (partition != nullptr)
    {
        name += partition;
    }
    name += '/';
    name += drone;
    return name;
}

} // namespace quadrille::sim
