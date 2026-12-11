#pragma once

#include "EVCSP.h"

namespace model {

// Select the information prepared from one arc-flow LP solve.
enum class BoundMethod {
    None, InitialLP, Slack, Route,
    Combined, // additive slack and route contributions, sharing the LP reference
    Embedded
};

// constraints (to reconstruct the slacks)
enum class BoundRow {
    Energy, PointRequirement, Duration, Adjustments, Completion,
    Chargers, Grid, PointCapacity, Peak, MakespanBound, PeakBound, ObjectiveFloor
};

// one weighted slack
struct SlackTerm {
    BoundRow kind; // constraint type
    int id; // vehicle ID or period; unused for variable bounds and objective floor
    double weight, rhs; // weight is the nonnegative multiplier; rhs is the right-hand side of the constraint
    bool lower; // slack direction (true for lower bound, false for upper bound)
};

// modified costs
// Arc weights obtained by dualizing the LP side constraints
struct BoundArc {
    int from, to;
    double cost; // modified cost with fixed LP multipliers
};

// EV charging network.
struct BoundRoute {
    int vehicleId, first, levels, sink; // source is node 0; time-power nodes precede sink.
    std::vector<BoundArc> arcs;
    double lpCost = 0.0; // cbar_r: modified route cost in the optimal primal LP solution
    double lpCostGuard = 0.0; // numerical allowance on the primal LP reference cost
};

// LP bound information for CP integration
struct LPBound {
    double value = 0.0; // initial LP bound
    double time = 0.0; // LP solve and bound preparation; model construction/extraction excluded
    double constant = 0.0; // Route: guarded z_L - sum_r cbar_r; Embedded: Lagrangian constant
    std::vector<BoundRoute> routes; // modified networks for all EVs
    double slackConstant = 0.0; // z_L rounded down after a numerical margin
    std::vector<SlackTerm> slacks; // nonzero weighted slacks, including retained inequalities
};

// Solve the same relaxation; export only the representation used by the selected method.
// Slack uses side multipliers; Route and Embedded share modified arc costs from the same LP.
// Combined exports both slack and route data from that single solve.
// Makespan bounds use the last occupied period.
LPBound lpBound(const EVCSP& data, const std::string& objective, double timeLimit,
                BoundMethod method);

} // namespace model
