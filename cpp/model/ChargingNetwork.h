#pragma once

#include "EVCSP.h"
#include "ChargingCommon.h"
#include "LPBound.h"

#include <ilcplex/ilocplex.h>
#include <utility>

namespace model {

// shared arc-flow formulation for MIP and LP-bound preprocessing.
struct ChargingNetwork {
    struct Route {
        int vehicleId, first, levels, sink;
        std::vector<std::pair<int, int>> arcs;
    };

    IloModel model;  // CPLEX model
    IloRangeArray flowRows, sideRows;
    std::vector<std::pair<BoundRow, int>> rowTags; // maps side rows to CP expressions
    IloNumVarArray arcVariables;
    IloExpr objectiveExpr; // cost or last occupied period
    IloNumVar z, peak; // last occupied period and peak power, respectively
    std::vector<std::vector<IloExpr>> powerLevel; // level per EV and period for schedule recovery
    std::vector<Route> routes;
    ChargingResult result; // initial bounds and any result established during construction

    // binary arcs for MIP; continuous arcs for the LP relaxation.
    ChargingNetwork(IloEnv env, const EVCSP& data, const std::string& objective,
                    IloNumVar::Type arcType = ILOBOOL);
};

} // namespace model
