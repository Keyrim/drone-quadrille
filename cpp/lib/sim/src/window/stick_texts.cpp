#include "window/stick_texts.hpp"

#include "sim/types/sticks_state.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <string_view>

namespace quadrille::sim
{

int centredNumberOf(float stick)
{
    constexpr float SCALE = 50.0F;
    return static_cast<int>(std::lround(std::clamp(stick, -1.0F, 1.0F) * SCALE));
}

int throttleNumberOf(float throttle)
{
    constexpr float SCALE = 100.0F;
    return static_cast<int>(std::lround(std::clamp(throttle, 0.0F, 1.0F) * SCALE));
}

std::string signedTextOf(int number)
{
    return (number > 0 ? "+" : "") + std::to_string(number);
}

std::string_view bannerOf(SticksState state)
{
    switch (state)
    {
        case SticksState::NO_RADIO:
            return "NO RADIO: MOVE A STICK";
        case SticksState::LOST:
            return "RADIO LOST";
        case SticksState::RECEIVING:
            return "";
        case SticksState::PAUSED:
            return "PAUSED";
        case SticksState::NO_DRONE:
            return "NO DRONE";
    }
    return "UNKNOWN";
}

} // namespace quadrille::sim
