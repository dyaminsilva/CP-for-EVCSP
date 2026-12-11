#pragma once

#include <ilcp/cp.h>
#include <vector>

namespace model {

// shared by the base CP model and all bound-integration variants
// these are the variables and constraints that are common to all CP models
struct Intervals {
    int vehicleId;
    IloIntervalVar I;                    // entire charging activity
    IloIntervalVarArray B;               // consecutive charging blocks
    std::vector<IloIntervalVarArray> J;   // power alternatives for each block
    IloIntExpr energy, points;           // aggregate expressions from the base model
};

} // namespace model
