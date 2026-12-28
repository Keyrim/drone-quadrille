#include "esc/services/dshot_request.hpp"

#include "esc/models/esc_commands.hpp"
#include "esc/utilities/dshot_frame.hpp"

#include <cassert>
#include <cstddef>

namespace quadrille::esc
{

void DshotRequest::ask(std::size_t output)
{
    assert(output < ESC_OUTPUTS);
    m_waiting = output;
}

void DshotRequest::onStart(DshotBurst &burst)
{
    if (!m_waiting.has_value())
    {
        return;
    }
    m_askedOutput = *m_waiting;
    m_waiting.reset();
    m_asking = &burst;
    setRequest(burst, m_askedOutput, true);
}

void DshotRequest::onOver()
{
    if (m_asking == nullptr)
    {
        return;
    }
    setRequest(*m_asking, m_askedOutput, false);
    m_asking = nullptr;
}

} // namespace quadrille::esc
