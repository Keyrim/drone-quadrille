#include "sim/utilities/describe.hpp"

#include "sim/types/link_state.hpp"

#include <string_view>

namespace quadrille::sim
{

std::string_view describe(LinkState state)
{
    switch (state)
    {
        case LinkState::JOINED:
            return "Gazebo waits for this program at each step";
        case LinkState::NOT_JOINED:
            return "this program has not joined Gazebo, or has left it: start it again";
        case LinkState::NO_GAZEBO:
            return "no Gazebo answers for this drone: start it first, with scripts/gazebo.sh, or "
                   "read its errors if it runs already";
        case LinkState::BUSY:
            return "another program has this drone: stop it first";
        case LinkState::OTHER_VERSION:
            return "Gazebo has the plugin of another version: build this program again, then start "
                   "both again";
        case LinkState::WRONG_STEP:
            return "a step of the world is not the period of the IMU: set its max_step_size to "
                   "0.001";
        case LinkState::FAILED:
            return "the link with Gazebo failed: read the errors of Gazebo, then start both again";
        case LinkState::WORLD_RESET:
            return "the world was reset, and the time of the drone never goes back: start this "
                   "program again";
        case LinkState::TOO_LATE:
            return "this program took too long to answer a step, and Gazebo goes on without it: "
                   "start it again";
        case LinkState::GAZEBO_GONE:
            return "Gazebo is gone: start it again, then this program";
    }
    return "the state of the link with Gazebo is unknown: start both again";
}

} // namespace quadrille::sim
