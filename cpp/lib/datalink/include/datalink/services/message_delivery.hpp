#pragma once

#include "datalink/types/delivery.hpp"

namespace quadrille::datalink
{

/**
 * @brief The delivery of a message type, for DatalinkManager::send(): ACKED unless its type says
 *        otherwise
 * @note Specialized next to its message by the component that owns it, with a constant
 *       `static constexpr Delivery DELIVERY`:
 *       `template <> struct MessageDelivery<fc_Status> { static constexpr Delivery DELIVERY =
 *       Delivery::NO_ACK; };`. A type sent through the reliable delivery needs none.
 * @tparam TMessage The structure nanopb makes of the message
 */
template <class TMessage>
struct MessageDelivery
{
    static constexpr Delivery DELIVERY = Delivery::ACKED; ///< The delivery of a type with none
};

} // namespace quadrille::datalink
