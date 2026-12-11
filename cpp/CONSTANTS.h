#pragma once

#include <array>

namespace constants {

// period duration and precision used
inline constexpr int ChargingPeriodMinutes = 5;
inline constexpr double Precision = 1e-5;

// optimization time in seconds; LP-based CP includes the LP solve and numerical bound preparation.
inline constexpr double TimeLimitSeconds = 300.0;
inline constexpr int SolverThreads = 8; // CPLEX threads and CP Optimizer workers
inline constexpr double RelativeOptimalityGap = 1e-4; // 0.01%
inline constexpr double LPAccuracyTolerance = 1e-5; // LP simplex feasibility and optimality tolerances
// optional valid inequalities and bounds
inline constexpr bool Strengthen = true;

// TOU tariffs per kWh and the fraction of the horizon used for the demand charge
inline constexpr std::array<double, 3> Tariffs = {1.0, 2.0, 3.0};
inline constexpr double ReferenceTariff = 1.0; // baseline tariff per kWh used to set the demand charge
inline constexpr double DemandChargeFactor = 0.5;

// W has four decimal places
inline constexpr int PowerScale = 10000;

// conversion used by the cost objective.
inline constexpr double PowerUnitsToKW = 0.6; // 1 unit = 0.6 kW

} // namespace constants
