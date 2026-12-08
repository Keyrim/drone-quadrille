#pragma once

/**
 * @file
 * @brief LogLine, a line of log of a node, as datalink carries it: through the ground delivery
 *        only, so it needs no MessageDelivery
 */

#include "datalink/constants/datalink_constants.hpp"
#include "log_line.pb.h"

namespace quadrille::diag
{

// the largest LogLine fits the payload of a record of the ground delivery
static_assert(diag_LogLine_size <= datalink::GROUND_PAYLOAD_SIZE,
              "a LogLine must fit the payload of a ground record");

} // namespace quadrille::diag
