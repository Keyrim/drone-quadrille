#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/transport_counters.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief Cuts a byte stream into frames at each 0x00, decodes each one (COBS), checks its CRC16
 *        and gives the blocks that passed, CRC removed
 *
 * The decoder decodes as the bytes come, in a buffer of the caller: it never allocates. A frame
 * that is not valid is dropped and counted, and the decoder waits for the next delimiter; two
 * delimiters in a row are not a frame and are not counted. Pure logic: no thread, no lock.
 */
class FramingDecoder
{
  public:
    /** @brief The smallest buffer: a block of BLOCK_SIZE and its 2 CRC bytes */
    static constexpr std::size_t DECODER_BUFFER_SIZE = BLOCK_SIZE + 2;

    /**
     * @brief Makes a decoder over a buffer
     * @param buffer The place for a frame while it is decoded; at least DECODER_BUFFER_SIZE
     *        bytes, checked with an assertion. A smaller buffer never overflows: the frames that
     *        do not fit are dropped as oversize.
     */
    explicit FramingDecoder(std::span<std::uint8_t> buffer);

    /**
     * @brief Takes bytes of the stream, in any chunks
     * @tparam TOnBlock A callable taking a std::span<const std::uint8_t>
     * @param bytes The bytes received
     * @param onBlock Called for each block that passed COBS and its CRC, CRC removed. The span is
     *        valid only during the call.
     */
    template <class TOnBlock>
    void feed(std::span<const std::uint8_t> bytes, TOnBlock onBlock)
    {
        for (const std::uint8_t byte : bytes)
        {
            const std::optional<std::span<const std::uint8_t>> block = push(byte);
            if (block.has_value())
            {
                onBlock(*block);
            }
        }
    }

    /** @brief What the decoder dropped since it was made */
    [[nodiscard]] TransportCounters counters() const;

  private:
    /** @brief Takes one byte; gives the block when it ends a valid frame */
    std::optional<std::span<const std::uint8_t>> push(std::uint8_t byte);
    /** @brief Ends a frame at its delimiter: checks it, counts it when it is dropped */
    std::optional<std::span<const std::uint8_t>> endFrame();
    /** @brief Starts over for the next frame */
    void reset();

    std::span<std::uint8_t> m_buffer;
    std::size_t m_length{0};    ///< Decoded bytes in the buffer
    std::size_t m_groupLeft{0}; ///< Data bytes still expected in the current COBS group
    std::uint8_t m_lastCode{0}; ///< Code of the last group opened; 0 before the first
    bool m_started{false};      ///< A byte of the frame was received
    bool m_oversize{false};     ///< The frame does not fit the buffer: skipped to its end
    TransportCounters m_counters{};
};

} // namespace quadrille::datalink
