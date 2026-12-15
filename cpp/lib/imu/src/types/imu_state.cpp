#include "imu/types/imu_state.hpp"

#include <string_view>

namespace quadrille::imu
{

std::string_view imuStateName(ImuState state)
{
    switch (state)
    {
        case ImuState::STARTING:
            return "starting";
        case ImuState::MEASURING:
            return "measuring";
        case ImuState::LOST:
            return "lost";
    }
    return "unknown";
}

} // namespace quadrille::imu
