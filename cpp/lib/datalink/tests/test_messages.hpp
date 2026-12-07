#pragma once

#include "datalink/services/message_delivery.hpp"
#include "datalink/types/delivery.hpp"
#include "test_messages.pb.h"

namespace quadrille::datalink
{

/** @brief TestNoAck, sent once, with no acknowledgement; TestAcked takes the default, ACKED */
template <>
struct MessageDelivery<datalink_test_TestNoAck>
{
    static constexpr Delivery DELIVERY = Delivery::NO_ACK; ///< The delivery of the type
};

} // namespace quadrille::datalink
