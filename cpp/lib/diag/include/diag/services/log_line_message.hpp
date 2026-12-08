#pragma once

/**
 * @file
 * @brief LogLine, a line of log of a node, as datalink carries it: through the reliable delivery
 *        only, so it needs no MessageDelivery
 */

#include "datalink/constants/datalink_constants.hpp"
#include "log_line.pb.h"

namespace quadrille::diag
{

// the largest LogLine fits the payload of a record of the reliable delivery
static_assert(diag_LogLine_size <= datalink::RELIABLE_PAYLOAD_SIZE,
              "a LogLine must fit the payload of a reliable record");

} // namespace quadrille::diag
