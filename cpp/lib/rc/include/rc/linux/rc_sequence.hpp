#pragma once

#include "rc/linux/rc_script_step.hpp"

#include <string>
#include <vector>

namespace quadrille::rc
{

/** @brief A flight that a scripted radio plays, and what is written about it */
struct RcSequence
{
    std::string about;               ///< What it does, for who reads it
    std::string expect;              ///< How the drone should fly it; may be empty
    std::vector<RcScriptStep> steps; ///< The script, in order
};

} // namespace quadrille::rc
