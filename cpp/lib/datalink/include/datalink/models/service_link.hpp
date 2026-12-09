#pragma once

#include "datalink/models/service_claim.hpp"

namespace quadrille::datalink
{

class AbsDatalinkService;

/**
 * @brief The place of a service in the list of its manager
 * @note A member of the service, or of its owner, made with it: the manager keeps its address
 *       while it is linked. `next` is written by the manager only, under its lock.
 */
struct ServiceLink
{
    AbsDatalinkService *service{}; ///< The service called; must outlive the link
    ServiceClaim claim{};          ///< What it claims
    ServiceLink *next{};           ///< The next service, in the order of linking
};

} // namespace quadrille::datalink
