#pragma once

#include <cstdint>
#include <string_view>

namespace quadrille::diag
{

/**
 * @brief Where a node writes its logs: its link to the PC
 * @note One implementation per node, each in its own files: the target of the program picks the
 *       one it links (rules/coding-rules/cpp.md, CPP-10).
 */
class AbsLogSink
{
  public:
    /** @brief Why start() failed */
    enum class StartResult : std::uint8_t
    {
        OK,        ///< The sink writes
        NO_OUTPUT, ///< The output of the node could not be opened
    };

  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsLogSink() = default;

  public:
    /**
     * @brief Open the output of the node; called once, before the first write()
     * @return OK if the sink writes, else why not
     */
    [[nodiscard]] virtual StartResult start() = 0;

    /**
     * @brief Write a whole line, its end of line included
     * @note Written in one call, so lines from two threads never mix; never waits for a reader:
     *       a line that cannot be written is lost. Callable from any task or thread, never from
     *       an interrupt.
     * @param line The line to write
     */
    virtual void write(std::string_view line) = 0;
};

} // namespace quadrille::diag
