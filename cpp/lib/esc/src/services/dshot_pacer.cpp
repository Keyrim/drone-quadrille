#include "esc/services/dshot_pacer.hpp"

#include <cstdint>

namespace quadrille::esc
{

DshotPacer::Frame DshotPacer::beginWrite()
{
    m_isWaiting = false;
    // A frame that runs is the current one: the other buffer is free
    m_written = m_current == Frame::FIRST ? Frame::SECOND : Frame::FIRST;
    return m_written;
}

DshotPacer::Frame DshotPacer::commit()
{
    m_beats = 0;
    if (m_isRunning)
    {
        m_isWaiting = true;
        return Frame::NONE;
    }
    return start(m_written);
}

DshotPacer::Frame DshotPacer::onFrameEnd()
{
    m_isRunning = false;
    return m_isWaiting ? start(m_written) : Frame::NONE;
}

DshotPacer::Frame DshotPacer::onBeat()
{
    if (m_isRunning)
    {
        ++m_lateFrames;
    }
    if (m_isWaiting)
    {
        return start(m_written);
    }
    if (m_current != Frame::STOPS && ++m_beats >= HOLD_BEATS)
    {
        m_current = Frame::STOPS;
        ++m_silences;
    }
    return start(m_current);
}

std::uint32_t DshotPacer::silences() const
{
    return m_silences;
}

std::uint32_t DshotPacer::lateFrames() const
{
    return m_lateFrames;
}

DshotPacer::Frame DshotPacer::start(Frame frame)
{
    m_current = frame;
    m_isRunning = true;
    m_isWaiting = false;
    return frame;
}

} // namespace quadrille::esc
