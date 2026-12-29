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
 *
 * A frame may announce a run of raw bytes that follow it, with no COBS nor delimiter: whoever is
 * given the frame calls takeRaw(), and the decoder copies the run whole to its place.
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
     * @tparam TOnRaw A callable taking nothing
     * @param bytes The bytes received
     * @param onBlock Called for each block that passed COBS and its CRC, CRC removed. The span is
     *        valid only during the call.
     * @param onRaw Called once the run of the last takeRaw() is whole in its place
     */
    template <class TOnBlock, class TOnRaw>
    void feed(std::span<const std::uint8_t> bytes, TOnBlock onBlock, TOnRaw onRaw)
    {
        while (!bytes.empty())
        {
            if (m_rawLeft != 0)
            {
                bytes = bytes.subspan(copyRaw(bytes));
                if (m_rawLeft == 0)
                {
                    onRaw();
                }
                continue;
            }
            const std::optional<std::span<const std::uint8_t>> block = push(bytes.front());
            bytes = bytes.subspan(1);
            if (block.has_value())
            {
                onBlock(*block);
            }
        }
    }

    /**
     * @brief Takes bytes of a stream that has no raw bytes, in any chunks
     * @tparam TOnBlock As above
     * @param bytes The bytes received
     * @param onBlock As above
     */
    template <class TOnBlock>
    void feed(std::span<const std::uint8_t> bytes, TOnBlock onBlock)
    {
        feed(bytes, onBlock, [] {});
    }

    /**
     * @brief Takes the next bytes of the stream as they are, not as frames
     * @note Called in the call of onBlock, for the bytes that follow the block given.
     * @param size How many bytes, not 0
     * @param place Where they are written, of `size` bytes, valid until onRaw is called or
     *              abandonRaw() returns; empty to skip them, onRaw being called all the same
     */
    void takeRaw(std::size_t size, std::span<std::uint8_t> place);

    /**
     * @brief Tells whether raw bytes are awaited
     * @return true from takeRaw() until they all came
     */
    [[nodiscard]] bool isTakingRaw() const;

    /** @brief Gives up the raw bytes awaited: their sender stopped in the middle of them. What
     * comes next is read as frames, and onRaw is not called */
    void abandonRaw();

    /** @brief What the decoder dropped since it was made */
    [[nodiscard]] TransportCounters counters() const;

  private:
    /** @brief Takes one byte; gives the block when it ends a valid frame */
    std::optional<std::span<const std::uint8_t>> push(std::uint8_t byte);
    /** @brief Copies raw bytes to their place @return How many of the bytes were raw */
    [[nodiscard]] std::size_t copyRaw(std::span<const std::uint8_t> bytes);
    /** @brief Ends a frame at its delimiter: checks it, counts it when it is dropped */
    std::optional<std::span<const std::uint8_t>> endFrame();
    /** @brief Starts over for the next frame */
    void reset();

    std::span<std::uint8_t> m_buffer;
    std::size_t m_length{0};            ///< Decoded bytes in the buffer
    std::size_t m_groupLeft{0};         ///< Data bytes still expected in the current COBS group
    std::uint8_t m_lastCode{0};         ///< Code of the last group opened; 0 before the first
    bool m_started{false};              ///< A byte of the frame was received
    bool m_oversize{false};             ///< The frame does not fit the buffer: skipped to its end
    std::size_t m_rawLeft{0};           ///< Raw bytes still to come
    std::span<std::uint8_t> m_rawPlace; ///< Where the next of them goes; empty when skipped
    TransportCounters m_counters{};
};

} // namespace quadrille::datalink
