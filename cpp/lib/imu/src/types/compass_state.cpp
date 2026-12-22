#include "imu/types/compass_state.hpp"

#include <string_view>

namespace quadrille::imu
{

std::string_view compassStateName(CompassState state)
{
    switch (state)
    {
        case CompassState::MEASURING:
            return "measuring";
        case CompassState::LOST:
            return "lost";
    }
    return "unknown";
}

} // namespace quadrille::imu
