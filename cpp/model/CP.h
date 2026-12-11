#pragma once

#include "EVCSP.h"
#include "ChargingCommon.h"
#include "LPBound.h"

namespace model {

// shared CP formulation; supports costs and makespan.
// the time budget includes LP solving, numerical bound preparation and CP optimization,
// but excludes model construction, extraction and final schedule recovery.
ChargingResult solveCP(const EVCSP& data,
                       const std::string& objective = "makespan",
                       double timeLimit = constants::TimeLimitSeconds,
                       bool log = true,
                       BoundMethod method = BoundMethod::None);

} // namespace model
