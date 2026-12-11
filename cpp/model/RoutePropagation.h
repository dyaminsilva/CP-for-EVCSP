#pragma once

#include "CPIntervals.h"
#include "LPBound.h"

namespace model {

// Downward-quantized coefficients for a vehicle's interval cost expression.
struct NativeCost {
    int vehicleId, first, levels;
    double scale = 1.0 / constants::Precision;
    double allowance = 0.0, reconstructionError = 0.0;
    IloInt change = 0, completion = 0;
    IloInt minimum = 0, maximum = 0; // guarded primal-LP lower bound and algebraic upper bound
    std::vector<std::vector<IloInt>> slots; // [period offset][power level]
};

// Recover slot, adjustment and completion coefficients from the modified LP arcs.
// Bound the expression using the optimal primal LP solution, without path optimization.
// Numerical preparation is timed separately from CP expression construction.
NativeCost nativeCost(const BoundRoute& route);

// Add one cost variable per EV, expressed on existing charging intervals.
// Returns z_L + sum_r(theta_r - cbar_r), with the numerical rounding allowances.
// No arc variables or path-label variables are added to CP.
// Accumulate numerical preparation time; CP variable/constraint construction is excluded.
IloNumExpr routePropagation(IloModel model, const LPBound& lp,
                            const std::vector<Intervals>& intervals, double& preparationTime);

} // namespace model
