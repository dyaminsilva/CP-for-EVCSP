#include "CP.h"
#include "SlackPropagation.h"
#include "RoutePropagation.h"
#include "EmbeddedPropagation.h"

#include <ilcp/cp.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

double optimizationTime(IloCP cp) {
    return std::max(0.0, cp.getInfo(IloCP::SolveTime) - cp.getInfo(IloCP::ExtractionTime));
}

// the native TimeLimit includes extraction; stop on optimization time instead.
class OptimizationTimeLimit final : public IloCP::Callback {
    double seconds_;
    bool extracted_ = false;
public:
    explicit OptimizationTimeLimit(double seconds) : seconds_(seconds) {}
    void invoke(IloCP cp, Reason reason) override {
        if (reason == EndExtraction) extracted_ = true;
        if (extracted_ && (reason == Periodic || reason == EndInitialPropagation || reason == Solution)
            && optimizationTime(cp) >= seconds_)
            cp.abortSearch();
    }
};

using model::Intervals;

// recover present charging blocks from the interval model (i.e., recover the solution)
std::vector<model::ChargingBlock> readBlocks(IloCP cp, const std::vector<Intervals>& routes) {
    std::vector<model::ChargingBlock> blocks;
    for (const auto& route : routes) {
        for (IloInt k = 0; k < route.B.getSize(); ++k) {
            if (!cp.isPresent(route.B[k])) continue;
            for (IloInt ell = 0; ell < route.J[k].getSize(); ++ell) {
                if (cp.isPresent(route.J[k][ell])) {
                    blocks.push_back({route.vehicleId, static_cast<int>(k) + 1, static_cast<int>(ell) + 1,
                        static_cast<int>(cp.getStart(route.B[k])), static_cast<int>(cp.getEnd(route.B[k]))});
                    break;
                }
            }
        }
    }
    return blocks;
}

// duration-budget constraints shared by every CP variant and both objectives
// return the aggregate energy expression for reuse by weighted-slack propagation
IloIntExpr durationBudget(IloModel model, const Intervals& route,
                          const std::vector<IloInt>& w, IloInt requirement, int window) {
    const IloEnv env = model.getEnv();
    const IloIntExpr chargingDuration = IloSizeOf(route.I);
    IloIntExpr blockDuration(env);
    IloIntExpr modeDuration(env);
    IloIntExpr aggregateEnergy(env);
    IloIntExpr energyDeficit(env);
    for (IloInt k = 0; k < route.B.getSize(); ++k)
        blockDuration += IloSizeOf(route.B[k], 0);
    for (std::size_t ell = 0; ell < w.size(); ++ell) {
        const std::string name = "h_r" + std::to_string(route.vehicleId) + "_l" + std::to_string(ell + 1);
        IloIntVar h(env, 0, window, name.c_str());
        IloIntExpr levelDuration(env);
        for (const auto& J : route.J)
            levelDuration += IloSizeOf(J[ell], 0);
        model.add(h == levelDuration); // total time at this power, across all blocks
        modeDuration += h;
        aggregateEnergy += w[ell] * h;
        if (ell + 1 < w.size())
            energyDeficit += (w.back() - w[ell]) * h;
    }
    model.add(chargingDuration == blockDuration);
    model.add(chargingDuration == modeDuration);
    // these supplement the energy constraint on individual mode intervals.
    model.add(aggregateEnergy >= requirement);
    model.add(energyDeficit <= w.back() * chargingDuration - requirement);
    return aggregateEnergy;
}

// builds the cost objective
IloNumExpr costObjective(IloEnv env, const model::EVCSP& data,
                        const std::vector<Intervals>& routes,
                        const std::vector<IloInt>& w, IloIntVar peak) {
    IloNumExpr cost(env);
    const double toKW = constants::PowerUnitsToKW / constants::PowerScale;
    const double hours = data.tau / 60.0;
    const int T = data.last_charging_period;

    // combine consecutive periods with the same tariff.
    for (int lo = 1; lo <= T;) {
        int hi = lo + 1;
        while (hi <= T && data.c[hi] == data.c[lo]) ++hi;
        for (const auto& route : routes) {
            for (const auto& J : route.J) {
                for (IloInt ell = 0; ell < J.getSize(); ++ell) {
                    cost += data.c[lo] * hours * toKW * w[ell]
                          * IloOverlapLength(env, J[ell], lo, hi, 0);
                }
            }
        }
        lo = hi;
    }
    cost += data.F * toKW * peak;
    return cost;
}

} // namespace

namespace model {
// solves the CP model
ChargingResult solveCP(const EVCSP& data, const std::string& objective, double timeLimit,
                       bool log, BoundMethod method) {
    const bool costs = objective == "costs";
    const bool strengthen = constants::Strengthen;
    const bool useLP = method != BoundMethod::None;
    const bool propagate = useLP && method != BoundMethod::InitialLP;
    const bool useSlack = method == BoundMethod::Slack
        || method == BoundMethod::Combined;
    const bool useRoute = method == BoundMethod::Route
        || method == BoundMethod::Combined;
    // instance bounds and expression construction are outside optimization time.
    const auto points = strengthen ? charging::pointBounds(data) : charging::PointBounds{};
    const IloInt gridCapacity = data.maxPower;
    std::vector<IloInt> w;
    for (std::size_t ell = 1; ell < data.W.size(); ++ell) {
        const IloInt power = data.W[ell];
        // a mode that alone exceeds the grid capacity can never be used.
        if (power > gridCapacity) break;
        w.push_back(power);
    }

    ChargingResult result;
    LPBound lp;
    // if LP bounds are used, they are computed before the CP model is built
    if (useLP) {
        lp = lpBound(data, objective, timeLimit, method);
        result.lowerBound = costs ? std::max(points.cost, lp.value) : std::ceil(lp.value);
        result.solveTime = lp.time;
        timeLimit = std::max(0.0, timeLimit - lp.time);
        if (log)
            std::cout << "Initial " << (costs ? "cost" : "makespan") << " LP bound: " << result.lowerBound
                      << " (" << lp.time << " seconds of LP solve and bound preparation)\n";
        if (timeLimit == 0.0) return result;
    }
    // aggregate data for the optional workload bounds
    IloInt totalRequirement = 0;
    IloInt totalDuration = 0;
    int earliest = data.last_charging_period;
    int lastEnd = 0;

    IloEnv env;
    try {
        IloModel model(env);
        IloCumulFunctionExpr chargerUsage(env);
        IloCumulFunctionExpr gridUsage(env);
        IloCumulFunctionExpr pointUsage(env); // discrete power points per period
        IloCumulFunctionExpr mandatoryGridUsage(env); // equivalent profile with a mandatory baseline
        IloCumulFunctionExpr mandatoryPointUsage(env); // equivalent power-point profile
        IloIntExprArray ends(env);
        std::vector<Intervals> routes;
        routes.reserve(data.vehicles.size());
        bool impossible = false;

        for (std::size_t rIndex = 0; rIndex < data.vehicles.size(); ++rIndex) {
            const auto& vehicle = data.vehicles[rIndex];
            // an EV already at its target needs neither a charger nor an interval
            if (vehicle.powerRequirement == 0) continue;
            const int first = vehicle.firstChargingPeriod;
            const int endMax = vehicle.lastChargingPeriod + 1;
            const int window = endMax - first;
            const IloInt requirement = vehicle.powerRequirement;
            if (data.B == 0 || w.empty() || window <= 0 ||
                requirement > static_cast<IloInt>(window) * w.back()) {
                model.add(IloFalseConstraint(env));
                impossible = true;
                result.explanation = "An EV cannot receive its required charge within its window and the available capacities.";
                break;
            }
            const IloInt duration = std::max<IloInt>(1, (requirement + w.back() - 1) / w.back());
            const int blockCount = w.size() == 1 ? 1 : std::min(data.N + 1, window);
            totalRequirement += requirement;
            totalDuration += duration;
            earliest = std::min(earliest, first);
            lastEnd = std::max(lastEnd, endMax);

            const std::string r = "r" + std::to_string(vehicle.id);
            routes.push_back({vehicle.id, IloIntervalVar(env), IloIntervalVarArray(env), {}});
            auto& route = routes.back();
            route.I.setName(("I_" + r).c_str());
            route.I.setStartMin(first);              // CP-f: code interval endpoints are shifted by one from the paper
            route.I.setStartMax(endMax - duration);
            route.I.setEndMax(endMax);               // CP-g: exclusive end of the last period
            route.I.setSizeMin(duration);            // minimum charging duration for this route.
            route.I.setSizeMax(window);
            IloIntExpr delivered(env);
            IloIntExpr assignedPoints(env);

            for (int k = 0; k < blockCount; ++k) {
                const std::string rk = r + "_k" + std::to_string(k + 1);
                IloIntervalVar B(env, ("B_" + rk).c_str()); // block interval variable
                B.setOptional();
                B.setStartMin(first + k);            // preceding present blocks have positive size
                B.setEndMax(endMax);
                B.setSizeMin(1);                     // (1b), directly in the interval domain
                B.setSizeMax(window - k);
                route.B.add(B);
                route.J.emplace_back(env);
                auto& J = route.J.back();

                for (std::size_t ell = 0; ell < w.size(); ++ell) {
                    const std::string name = "J_" + rk + "_l" + std::to_string(ell + 1);
                    IloIntervalVar mode(env, name.c_str()); // the J interval variable for the power alternative
                    mode.setOptional();
                    mode.setStartMin(first + k);
                    mode.setEndMax(endMax);
                    mode.setSizeMin(1);
                    mode.setSizeMax(window - k);
                    J.add(mode);
                    gridUsage += IloPulse(mode, w[ell]);
                    delivered += w[ell] * IloSizeOf(mode, 0);
                    if (strengthen) {
                        const IloInt level = static_cast<IloInt>(ell + 1);
                        pointUsage += IloPulse(mode, level);
                        assignedPoints += level * IloSizeOf(mode, 0);
                    }
                }
                model.add(IloAlternative(env, B, J)); // CP-c (one power alternative per block)
            }
            model.add(IloSpan(env, route.I, route.B)); // CP-b (link the route interval to its blocks)
            for (int k = 0; k + 1 < blockCount; ++k) {
                model.add(IloPresenceOf(env, route.B[k + 1]) <= IloPresenceOf(env, route.B[k])); // CP-d (block k+1 can only be present if block k is present)
                // Native precedence is inactive if either interval is absent; CP-d supplies the prefix.
                model.add(IloEndAtStart(env, route.B[k], route.B[k + 1])); // CP-e (block k+1 starts exactly when block k ends)
                for (IloInt ell = 0; ell < route.J[k].getSize(); ++ell) {
                    model.add(IloPresenceOf(env, route.J[k][ell]) +
                              IloPresenceOf(env, route.J[k + 1][ell]) <= 1); // (1a)
                }
            }
            model.add(delivered >= requirement);     // CP-j (required energy)

            route.energy = durationBudget(model, route, w, requirement, window);
            route.points = assignedPoints;

            // mandatory minimum grid consumption, shared by every CP variant
            // contiguous blocks cover I_r: baseline power plus the selected mode increments
            mandatoryGridUsage += IloPulse(route.I, w.front());
            if (strengthen)
                mandatoryPointUsage += IloPulse(route.I, 1);
            for (const auto& J : route.J) {
                for (std::size_t ell = 1; ell < w.size(); ++ell) {
                    mandatoryGridUsage += IloPulse(J[ell], w[ell] - w.front());
                    if (strengthen)
                        mandatoryPointUsage += IloPulse(J[ell], static_cast<IloInt>(ell));
                }
            }

            if (strengthen)
                model.add(assignedPoints >= static_cast<IloInt>(points.required[rIndex])); // (2b) point requirement
            chargerUsage += IloPulse(route.I, 1);
            ends.add(IloEndOf(route.I));
        }
        if (routes.empty() && !impossible) {
            result.status = ChargingStatus::Optimal;
            result.lowerBound = 0.0;
            env.end();
            return result;
        }
        if (!impossible) {
            model.add(chargerUsage <= data.B);           // CP-h (charger capacity)
            model.add(gridUsage <= gridCapacity);        // CP-i (grid capacity)
            model.add(mandatoryGridUsage <= gridCapacity); // same capacity, using the mandatory baseline
            const IloIntExpr makespan = IloMax(ends);
            if (strengthen) {
                const IloInt capacity = std::min(gridCapacity, static_cast<IloInt>(data.B) * w.back());
                const IloInt gridBound = (totalRequirement + capacity - 1) / capacity;
                const IloInt chargerBound = (totalDuration + data.B - 1) / data.B;
                const IloInt discreteBound = static_cast<IloInt>((points.total + points.capacity - 1) / points.capacity);
                const IloInt workloadBound = earliest + std::max({gridBound, chargerBound, discreteBound});
                if (!costs) result.lowerBound = std::max(result.lowerBound, static_cast<double>(workloadBound - 1));
                if (workloadBound > lastEnd) {
                    model.add(IloFalseConstraint(env));
                    result.explanation = "Total charging workload exceeds what the grid/chargers can deliver within the horizon.";
                }
                model.add(pointUsage <= static_cast<IloInt>(points.capacity)); // (2b) point capacity
                model.add(mandatoryPointUsage <= static_cast<IloInt>(points.capacity));
                model.add(makespan >= workloadBound); // (4) makespan lower bound
            }
            // Only cost runs use peak demand and the electricity-cost expression.
            IloIntVar peak(env, 0, costs ? gridCapacity : 0);
            IloNumExpr cost(env);
            if (costs) {
                model.add(gridUsage <= peak);            // CP-k
                model.add(mandatoryGridUsage <= peak);   // expose the baseline to peak-demand propagation too
                cost = costObjective(env, data, routes, w, peak);
            }

            // Each helper returns a complete lower bound, including its LP reference.
            IloNumExpr propagatedBound(env);
            if (useSlack)
                propagatedBound = slackPropagation(model, data, lp, routes, makespan, peak, cost);
            double preparationTime = 0.0;
            if (method == BoundMethod::Embedded) {
                propagatedBound = embeddedPropagation(model, lp, routes, preparationTime);
            } else if (useRoute) {
                const IloNumExpr routeBound = routePropagation(model, lp, routes, preparationTime);
                if (useSlack) {
                    // Paper (12): z_L + sum_r(theta_r - cbar_r) + weighted slacks.
                    // The route bound already includes z_L, so remove the slack reference before adding.
                    const IloNumExpr weightedSlacks = propagatedBound - lp.slackConstant;
                    propagatedBound = routeBound + weightedSlacks;
                } else {
                    propagatedBound = routeBound;
                }
            }
            result.solveTime += preparationTime;
            timeLimit = std::max(0.0, timeLimit - preparationTime);

            if (costs) {
                IloNumExpr objectiveCost(env);
                objectiveCost += (strengthen || useLP)
                    ? IloMax(cost, std::max(points.cost, result.lowerBound)) : cost; // here the bounds are incorporated
                if (propagate)
                    objectiveCost = IloMax(objectiveCost, propagatedBound);
                model.add(IloMinimize(env, objectiveCost)); // CP-a
                result.lowerBound = std::max(result.lowerBound, points.cost);
            } else {
                if (useLP) {
                    // LP bounds count the last occupied period; CP uses the exclusive end
                    // keep an integer objective so an incumbent also limits the propagated bound
                    // for makespan, we add explicit constraints for the bounds
                    model.add(makespan >= result.lowerBound + 1);
                    if (propagate)
                        model.add(makespan >= propagatedBound + 1);
                }
                model.add(IloMinimize(env, makespan));    // Section 4.2: makespan objective (replaces CP-a)
            }
        }

        if (timeLimit <= 0.0) {
            env.end();
            return result;
        }
        OptimizationTimeLimit optimizationLimit(timeLimit);
        IloCP cp(model);
        cp.setParameter(IloCP::TimeMode, IloCP::ElapsedTime);
        cp.setParameter(IloCP::PeriodicCallbackMinDelay, 0.01); // check the optimization budget frequently
        cp.setParameter(IloCP::Workers, constants::SolverThreads);
        cp.setParameter(IloCP::LogVerbosity, log ? IloCP::Terse : IloCP::Quiet);
        cp.setParameter(IloCP::RelativeOptimalityTolerance, constants::RelativeOptimalityGap);
        cp.addCallback(&optimizationLimit);
        if (log)
            std::cout << "CP optimization time limit (excluding extraction): " << timeLimit << " seconds\n";
        const bool found = cp.solve();
        result.solveTime += optimizationTime(cp);
        result.branches = cp.getInfo(IloCP::NumberOfBranches);
        const auto status = cp.getStatus();
        if (status == IloAlgorithm::Optimal) result.status = ChargingStatus::Optimal;
        else if (found) result.status = ChargingStatus::Feasible;
        else if (status == IloAlgorithm::Infeasible) result.status = ChargingStatus::Infeasible;
        if (cp.hasObjective()) {
            // only makespan uses an exclusive end in CP
            const double bound = cp.getObjBound() - (costs ? 0.0 : 1.0);
            if (std::isfinite(bound)) result.lowerBound = std::max(result.lowerBound, bound);
        }
        if (result.hasSolution()) { // recover the solution
            result.blocks = readBlocks(cp, routes);
            for (const auto& block : result.blocks)
                result.completionTime = std::max(result.completionTime, block.end);
            result.objectiveValue = costs ? cp.getObjValue() : std::max(0, result.completionTime - 1);
            result.lowerBound = std::min(result.lowerBound, result.objectiveValue);
        }
        // release the CP solver before its environment
        cp.end();
        env.end();
        return result;
    } catch (const IloException& ex) {
        const std::string message = ex.getMessage();
        env.end();
        throw std::runtime_error("CP Optimizer: " + message);
    } catch (...) {
        env.end();
        throw;
    }
}

} // namespace model
