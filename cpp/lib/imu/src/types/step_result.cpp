#include "imu/types/step_result.hpp"

#include <string_view>

namespace quadrille::imu
{

std::string_view stepResultName(StepResult result)
{
    switch (result)
    {
        case StepResult::OK:
            return "ok";
        case StepResult::NO_ANSWER:
            return "no answer";
        case StepResult::WRONG_DEVICE:
            return "wrong device";
        case StepResult::BUS_ERROR:
            return "bus error";
        case StepResult::BUS_STUCK:
            return "bus stuck";
    }
    return "unknown";
}

} // namespace quadrille::imu
