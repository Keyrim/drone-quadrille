#include "datalink/services/frame_queue.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/frame.hpp"
#include "datalink/types/neighbour.hpp"

#include <algorithm>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

FrameQueue::FrameQueue(std::span<Frame> frames)
    : m_frames(frames)
{
}

FrameQueue::PushResult FrameQueue::push(Neighbour from,
                                        std::span<const std::uint8_t> bytes,
                                        std::uint8_t link)
{
    if (bytes.size() > FRAME_SIZE)
    {
        return PushResult::TOO_LARGE;
    }
    if (m_count == m_frames.size())
    {
        return PushResult::FULL;
    }
    Frame &frame = m_frames[(m_head + m_count) % m_frames.size()];
    std::ranges::copy(bytes, frame.bytes.begin());
    frame.size = bytes.size();
    frame.from = from;
    frame.link = link;
    ++m_count;
    return PushResult::OK;
}

std::optional<Frame> FrameQueue::pop()
{
    if (m_count == 0)
    {
        return std::nullopt;
    }
    const Frame &frame = m_frames[m_head];
    m_head = (m_head + 1) % m_frames.size();
    --m_count;
    return frame;
}

bool FrameQueue::isEmpty() const
{
    return m_count == 0;
}

} // namespace quadrille::datalink
