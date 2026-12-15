#include "imu/types/imu_step.hpp"

#include <string_view>

namespace quadrille::imu
{

std::string_view imuStepName(ImuStep step)
{
    switch (step)
    {
        case ImuStep::PROBE:
            return "probe";
        case ImuStep::CONFIGURE:
            return "configure";
        case ImuStep::READ:
            return "read";
    }
    return "unknown";
}

} // namespace quadrille::imu
