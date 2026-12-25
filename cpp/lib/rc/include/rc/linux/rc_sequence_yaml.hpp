#pragma once

#include "rc/linux/rc_sequence.hpp"

#include <cstdint>
#include <string>
#include <string_view>

namespace quadrille::rc
{

/** @brief Why a text is not a sequence */
enum class SequenceResult : std::uint8_t
{
    OK,        ///< A sequence
    NOT_YAML,  ///< Not YAML, or more than one document
    BAD_KEY,   ///< A key is unknown, or written twice
    MISSING,   ///< A required key is missing
    BAD_VALUE, ///< A value is not of its kind, or out of its range
    NO_STEP    ///< No step
};

/**
 * @brief Read a sequence out of the text of its YAML file, its format in docs/process/sequences.md
 * @note The calls to yaml-cpp, which throws, are caught here.
 * @param text The text of the file
 * @param sequence Set to the sequence on OK; left as it is otherwise
 * @param error Set to "line <n>: " and what is wrong there, for the log, when the result is not OK
 * @return OK, or why the text is refused
 */
[[nodiscard]] SequenceResult parseRcSequence(std::string_view text,
                                             RcSequence &sequence,
                                             std::string &error);

} // namespace quadrille::rc
