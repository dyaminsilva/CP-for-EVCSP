#include "LPBound.h"
#include "ChargingNetwork.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>

using namespace model;

namespace {

// a relative safety margin for quantities read from the optimal LP solution.
double numericalMargin(double value) {
    return std::max(constants::Precision, constants::LPAccuracyTolerance)
        * std::max(1.0, std::abs(value));
}

// side-constraint multipliers, with the minimization sign convention enforced.
IloNumArray sideMultipliers(IloCplex cplex, const ChargingNetwork& network) {
    IloNumArray dual(cplex.getEnv());
    cplex.getDuals(dual, network.sideRows);
    for (IloInt i = 0; i < network.sideRows.getSize(); ++i) {
        const auto row = network.sideRows[i];
        double& multiplier = dual[i];
        if (row.getLB() <= -IloInfinity) multiplier = std::min(0.0, multiplier);
        if (row.getUB() >= IloInfinity) multiplier = std::max(0.0, multiplier);
    }
    return dual;
}

// Paper (7), also retaining weighted slacks of the makespan and peak variable bounds.
void exportWeightedSlack(IloCplex cplex, const ChargingNetwork& network,
                         double optimum, LPBound& lp) {
    constexpr double zeroTolerance = 1e-12; // omit negligible slack weights
    lp.slackConstant = std::floor((optimum - numericalMargin(optimum))
                                  / constants::Precision) * constants::Precision; // store the initial LP bound
    IloNumArray dual = sideMultipliers(cplex, network); // optimal side-constraint multipliers
    for (IloInt i = 0; i < network.sideRows.getSize(); ++i) {
        const double multiplier = dual[i];
        if (std::abs(multiplier) > zeroTolerance) {
            const auto [kind, id] = network.rowTags[i];
            lp.slacks.push_back({kind, id, std::abs(multiplier),
                multiplier > 0.0 ? network.sideRows[i].getLB() : network.sideRows[i].getUB(),
                multiplier > 0.0});
        }
    }
    // read the variable-bound weights directly from the optimal LP's reduced costs.
    for (const auto variable : {network.z, network.peak}) {
        if (!cplex.isExtracted(variable)) continue; // peak is unused for makespan
        const double reducedCost = cplex.getReducedCost(variable);
        if (std::abs(reducedCost) <= zeroTolerance) continue;
        const bool lower = reducedCost > 0.0;
        lp.slacks.push_back({variable.getId() == network.z.getId() ? BoundRow::MakespanBound : BoundRow::PeakBound,
            0, std::abs(reducedCost), lower ? variable.getLB() : variable.getUB(), lower});
    }
    dual.end();
}

// Shared modified arc costs; route propagation uses primal references, embedded propagation uses paths.
void exportModifiedCosts(IloCplex cplex, const ChargingNetwork& network,
                         double optimum, BoundMethod method, LPBound& lp) {
    const IloEnv env = cplex.getEnv();
    IloNumArray dual = sideMultipliers(cplex, network);
    IloExpr modified(env);
    // Subtract each side constraint's LHS, weighted by its dual multiplier.
    modified += network.objectiveExpr;
    for (IloInt i = 0; i < network.sideRows.getSize(); ++i)
        modified -= dual[i] * network.sideRows[i].getExpr();

    std::map<IloInt, long double> coefficients;
    for (auto term = modified.getLinearIterator(); term.ok(); ++term)
        coefficients[term.getVar().getId()] += term.getCoef(); // collect the coefficients

    IloNumArray primal(env);
    cplex.getValues(primal, network.arcVariables);
    IloInt column = 0;
    long double referenceCost = 0.0, referenceMagnitude = std::abs(optimum);
    // we read the optimal LP flows
    for (const auto& route : network.routes) {
        lp.routes.push_back({route.vehicleId, route.first, route.levels, route.sink, {}});
        auto& exported = lp.routes.back();
        long double routeCost = 0.0, routeMagnitude = 0.0;
        for (const auto& [from, to] : route.arcs) {
            const double cost = static_cast<double>(coefficients[network.arcVariables[column].getId()]);
            exported.arcs.push_back({from, to, cost});
            const long double contribution = static_cast<long double>(cost) * primal[column];
            routeCost += contribution;
            routeMagnitude += std::abs(contribution);
            ++column;
        }
        exported.lpCost = static_cast<double>(routeCost); // cbar_r in the optimal primal LP
        exported.lpCostGuard = numericalMargin(static_cast<double>(routeMagnitude));
        referenceCost += routeCost;
        referenceMagnitude += routeMagnitude;
    }
    // Adjust the LP reference values conservatively, including cancellation in the sums.
    lp.constant = optimum - static_cast<double>(referenceCost)
        - numericalMargin(static_cast<double>(referenceMagnitude));
    if (method == BoundMethod::Embedded) {
        // Lagrangian constant: side-row RHS terms and minima of the non-arc terms.
        long double constant = modified.getConstant(), magnitude = std::abs(constant);
        for (IloInt i = 0; i < network.sideRows.getSize(); ++i) {
            if (dual[i] == 0.0) continue;
            const double rhs = dual[i] > 0.0 ? network.sideRows[i].getLB() : network.sideRows[i].getUB();
            const long double term = static_cast<long double>(dual[i]) * rhs;
            constant += term;
            magnitude += std::abs(term);
        }
        for (const auto variable : {network.z, network.peak}) {
            const long double coefficient = coefficients[variable.getId()];
            const long double term = coefficient * (coefficient >= 0.0 ? variable.getLB() : variable.getUB());
            constant += term;
            magnitude += std::abs(term);
        }
        lp.constant = static_cast<double>(constant)
            - std::max(numericalMargin(optimum), 1e-10 * static_cast<double>(magnitude));
    }
    primal.end();
    modified.end();
    dual.end();
}

} // namespace

// builds the continuous relaxation and prepares the selected integration from its optimal solution
LPBound model::lpBound(const EVCSP& data, const std::string& objective, double timeLimit,
                       BoundMethod method) {
    LPBound lp;
    IloEnv env;
    try {
        ChargingNetwork network(env, data, objective, ILOFLOAT);
        lp.value = network.result.lowerBound;
        if (!network.result.hasSolution() && timeLimit > 0.0) {
            IloCplex cplex(network.model);
            // deterministic LP preprocessing
            cplex.setParam(IloCplex::Param::RootAlgorithm, IloCplex::Dual);
            cplex.setParam(IloCplex::Param::Parallel, 1);
            cplex.setParam(IloCplex::Param::Simplex::Tolerances::Feasibility, constants::LPAccuracyTolerance);
            cplex.setParam(IloCplex::Param::Simplex::Tolerances::Optimality, constants::LPAccuracyTolerance);
            cplex.setParam(IloCplex::Param::ClockType, 2);
            cplex.setParam(IloCplex::Param::Threads, constants::SolverThreads);
            cplex.setParam(IloCplex::Param::TimeLimit, timeLimit);
            cplex.setOut(env.getNullStream());
            cplex.setWarning(env.getNullStream());
            const double start = cplex.getCplexTime();
            cplex.solve();
            // Only a reported LP optimum is used, with a conservative numerical margin.
            if (cplex.getCplexStatus() == IloCplex::Optimal) {
                const double value = cplex.getObjValue();
                const double margin = numericalMargin(value);
                const double bound = std::floor((value - margin) / constants::Precision) * constants::Precision;
                lp.value = std::max(lp.value, bound);
                if (method == BoundMethod::Slack || method == BoundMethod::Combined)
                    exportWeightedSlack(cplex, network, value, lp);
                if (method == BoundMethod::Route || method == BoundMethod::Combined
                    || method == BoundMethod::Embedded)
                    exportModifiedCosts(cplex, network, value, method, lp);
            }
            lp.time = cplex.getCplexTime() - start; // LP solve and numerical bound preparation
            cplex.end();
        }
        env.end();
    } catch (const IloException& ex) {
        const std::string message = ex.getMessage();
        env.end();
        throw std::runtime_error("CPLEX: " + message);
    } catch (...) {
        env.end();
        throw;
    }
    return lp;
}
