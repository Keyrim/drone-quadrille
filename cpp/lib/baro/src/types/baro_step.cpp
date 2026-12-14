#include "baro/types/baro_step.hpp"

#include <string_view>

namespace quadrille::baro
{

std::string_view baroStepName(BaroStep step)
{
    switch (step)
    {
        case BaroStep::PROBE:
            return "probe";
        case BaroStep::CONFIGURE:
            return "configure";
        case BaroStep::READ:
            return "read";
    }
    return "unknown";
}

} // namespace quadrille::baro
