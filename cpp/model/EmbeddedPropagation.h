#pragma once

#include "CPIntervals.h"
#include "LPBound.h"

namespace model {

// Forward/backward path labels linked to charging intervals; original objective units.
IloNumExpr embeddedPropagation(IloModel model, const LPBound& lp,
                               const std::vector<Intervals>& routes, double& preparationTime);

} // namespace model
