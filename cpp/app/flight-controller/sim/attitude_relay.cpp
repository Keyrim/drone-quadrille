#include "attitude_relay.hpp"

#include "attitude/models/attitude_data.hpp"
#include "attitude/services/abs_attitude_listener.hpp"

namespace quadrille
{

AttitudeRelay::AttitudeRelay(attitude::AbsAttitudeListener &first,
                             attitude::AbsAttitudeListener &second)
    : m_first(first),
      m_second(second)
{
}

void AttitudeRelay::onAttitude(const attitude::AttitudeData &data)
{
    m_first.onAttitude(data);
    m_second.onAttitude(data);
}

} // namespace quadrille
