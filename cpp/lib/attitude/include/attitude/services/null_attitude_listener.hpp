#pragma once

#include "attitude/services/abs_attitude_listener.hpp"

namespace quadrille::attitude
{

struct AttitudeData;

/** @brief A listener of the attitude that does nothing */
class NullAttitudeListener final : public AbsAttitudeListener
{
  public:
    /** @brief Ignore the data */
    void onAttitude(const AttitudeData & /*data*/) override
    {
    }
};

} // namespace quadrille::attitude
