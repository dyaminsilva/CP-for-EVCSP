#pragma once

#include "CPIntervals.h"
#include "LPBound.h"

namespace model {

// Weighted slacks of the retained LP rows, expressed on the existing CP variables.
// Returns lp.slackConstant + sum of weighted slacks (a complete lower bound).
// Makespan is the exclusive CP end; peak and cost are used only for cost-objective rows.
IloNumExpr slackPropagation(IloModel model, const EVCSP& data, const LPBound& lp,
                            const std::vector<Intervals>& routes, IloIntExpr makespan,
                            IloIntVar peak, IloNumExpr cost);

} // namespace model
