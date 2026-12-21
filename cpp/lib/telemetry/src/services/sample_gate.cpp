#include "telemetry/services/sample_gate.hpp"

#include <act_os/clock.hpp>

#include <chrono>
#include <cstdint>

namespace quadrille::telemetry
{

namespace
{

    constexpr std::int64_t MICROSECONDS_PER_SECOND = 1'000'000;

    std::int64_t floorDivide(std::int64_t value, std::int64_t divisor)
    {
        std::int64_t quotient = value / divisor;
        if (value % divisor < 0)
        {
            --quotient;
        }
        return quotient;
    }

    /** @brief The index of the period of a time: floor(time * hz / 1 s), without overflow */
    std::int64_t periodOf(std::int64_t microseconds, std::int64_t hz)
    {
        const std::int64_t seconds = floorDivide(microseconds, MICROSECONDS_PER_SECOND);
        const std::int64_t rest = microseconds - (seconds * MICROSECONDS_PER_SECOND);
        return (seconds * hz) + ((rest * hz) / MICROSECONDS_PER_SECOND);
    }

} // namespace

bool SampleGate::keep(act::os::Clock::time_point time,
                      std::uint16_t appliedHz,
                      std::uint16_t naturalHz)
{
    if (appliedHz >= naturalHz)
    {
        return appliedHz != 0;
    }
    if (appliedHz == 0)
    {
        return false;
    }
    if (appliedHz != m_hz)
    {
        m_hz = appliedHz;
        m_hasPeriod = false;
    }
    const std::int64_t period = periodOf(
        std::chrono::duration_cast<std::chrono::microseconds>(time.time_since_epoch()).count(),
        appliedHz);
    if (m_hasPeriod && period == m_period)
    {
        return false;
    }
    m_hasPeriod = true;
    m_period = period;
    return true;
}

} // namespace quadrille::telemetry
