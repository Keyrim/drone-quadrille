#pragma once

namespace quadrille::datalink
{

/**
 * @brief Run a turn of datalink: posted to its active object by the tick, by a block received, by
 *        a message sent and by a call of runLocked(), one at most waiting
 * @note It carries nothing: a turn takes what is queued for it.
 */
struct DatalinkWakeUp
{
};

} // namespace quadrille::datalink
