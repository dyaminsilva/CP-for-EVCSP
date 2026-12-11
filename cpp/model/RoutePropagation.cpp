#include "RoutePropagation.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <stdexcept>

using namespace model;

NativeCost model::nativeCost(const BoundRoute& route) {
    NativeCost costs;
    costs.vehicleId = route.vehicleId;
    costs.first = route.first;
    costs.levels = route.levels;
    const int periods = (route.sink - 1) / route.levels;
    if (periods < 1 || periods * route.levels + 1 != route.sink)
        throw std::runtime_error("Invalid route dimensions");

    std::map<std::pair<int, int>, double> arcs;
    for (const auto& arc : route.arcs) arcs[{arc.from, arc.to}] = arc.cost;
    const auto node = [&](int t, int ell) { return 1 + t * route.levels + ell; };

    // A same-level continuation gives the slot cost. A level change adds the
    // adjustment coefficient; a sink arc adds the completion coefficient * time.
    double change = 0.0, completion = 0.0;
    bool gotChange = false, gotCompletion = false;
    for (const auto& arc : route.arcs) {
        if (!arc.from) continue;
        const int t = (arc.from - 1) / route.levels;
        const int ell = (arc.from - 1) % route.levels;
        if (t == periods - 1) continue;
        const double base = arcs.at({arc.from, node(t + 1, ell)});
        if (arc.to == route.sink && !gotCompletion) {
            completion = (arc.cost - base) / (route.first + t);
            gotCompletion = true;
        } else if (arc.to != route.sink && (arc.to - 1) % route.levels != ell && !gotChange) {
            change = arc.cost - base;
            gotChange = true;
        }
    }
    const auto quantize = [&](double value) {
        const double scaled = std::floor(value * costs.scale);
        if (!std::isfinite(scaled) || std::abs(scaled) > 1e9)
            throw std::runtime_error("Route coefficient out of range");
        return static_cast<IloInt>(scaled);
    };
    costs.change = quantize(change);
    costs.completion = quantize(completion);
    std::vector<std::vector<double>> base(periods, std::vector<double>(route.levels));
    costs.slots.resize(periods, std::vector<IloInt>(route.levels));
    for (int t = 0; t < periods; ++t) {
        for (int ell = 0; ell < route.levels; ++ell) {
            const int v = node(t, ell);
            base[t][ell] = t + 1 < periods ? arcs.at({v, node(t + 1, ell)})
                                         : arcs.at({v, route.sink}) - completion * (route.first + t);
            costs.slots[t][ell] = quantize(base[t][ell]);
        }
    }

    // Check the interval representation and bound its rounding error per arc.
    double maximumUpwardError = 0.0, maximumDownwardError = 0.0;
    for (const auto& arc : route.arcs) {
        IloInt weight = 0;
        double reconstructed = 0.0;
        if (arc.from) {
            const int t = (arc.from - 1) / route.levels;
            const int ell = (arc.from - 1) % route.levels;
            weight = costs.slots[t][ell];
            reconstructed = base[t][ell];
            if (arc.to == route.sink) {
                weight += costs.completion * (route.first + t);
                reconstructed += completion * (route.first + t);
            } else if ((arc.to - 1) % route.levels != ell) {
                weight += costs.change;
                reconstructed += change;
            }
        }
        const double error = std::abs(reconstructed - arc.cost);
        costs.reconstructionError = std::max(costs.reconstructionError, error);
        if (error > 1e-8 * std::max(1.0, std::abs(arc.cost)))
            throw std::runtime_error("Modified arc costs do not admit the native interval representation");
        maximumUpwardError = std::max(maximumUpwardError, weight / costs.scale - arc.cost);
        maximumDownwardError = std::max(maximumDownwardError, arc.cost - weight / costs.scale);
        if (arc.from >= arc.to) throw std::runtime_error("Non-topological arc");
    }

    // Every route uses at most periods + 1 arcs. Adjust cbar_r from the primal
    // LP for numerical residuals and downward coefficient rounding.
    costs.allowance = (periods + 1) * (maximumUpwardError + 1e-12);
    const double roundingLoss = (periods + 1) * (maximumDownwardError + 1e-12);
    const double minimum = std::floor((route.lpCost - route.lpCostGuard - roundingLoss) * costs.scale);

    // A finite CP domain needs only a safe upper bound: at most one level per
    // period, periods - 1 adjustments, and completion within the route window.
    IloInt maximum = std::max<IloInt>(0, costs.change) * (periods - 1)
                   + std::max<IloInt>(0, costs.completion) * (route.first + periods - 1);
    for (const auto& row : costs.slots)
        maximum += std::max<IloInt>(0, *std::max_element(row.begin(), row.end()));
    if (!std::isfinite(minimum) || std::abs(minimum) > 1e9 || maximum > 1e9 || minimum > maximum)
        throw std::runtime_error("Out-of-range modified route cost bounds");
    costs.minimum = static_cast<IloInt>(minimum);
    costs.maximum = maximum;
    return costs;
}

IloNumExpr model::routePropagation(IloModel model, const LPBound& lp,
                                   const std::vector<Intervals>& intervals, double& preparationTime) {
    const IloEnv env = model.getEnv();
    if (lp.routes.empty()) return IloNumExpr(env, 0.0);
    IloNumExpr total(env, lp.constant);
    std::map<int, const Intervals*> byId;
    for (const auto& route : intervals) byId[route.vehicleId] = &route;
    for (const auto& route : lp.routes) {
        const auto start = std::chrono::steady_clock::now();
        const auto costs = nativeCost(route);
        preparationTime += std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        const auto& interval = *byId.at(route.vehicleId);
        IloIntExpr expression(env);

        // Merge adjacent equal slot coefficients into one overlap expression.
        for (int ell = 0; ell < costs.levels; ++ell) {
            for (int t = 0; t < static_cast<int>(costs.slots.size());) {
                int end = t + 1;
                while (end < static_cast<int>(costs.slots.size())
                       && costs.slots[end][ell] == costs.slots[t][ell]) ++end;
                if (costs.slots[t][ell]) {
                    for (const auto& J : interval.J)
                        expression += costs.slots[t][ell]
                            * IloOverlapLength(env, J[ell], costs.first + t, costs.first + end, 0);
                }
                t = end;
            }
        }
        if (costs.change) {
            expression -= costs.change; // number of adjustments = active blocks - 1
            for (IloInt k = 0; k < interval.B.getSize(); ++k)
                expression += costs.change * IloPresenceOf(env, interval.B[k]);
        }
        if (costs.completion)
            expression += costs.completion * (IloEndOf(interval.I) - 1);

        // Scaled theta_r equals the interval cost, with a guarded LP lower bound.
        IloIntVar theta(env, costs.minimum, costs.maximum);
        model.add(theta == expression);
        // With lp.constant: z_L + sum_r (theta_r - cbar_r), after rescaling and rounding guards.
        total += theta / costs.scale - costs.allowance;
    }
    return total;
}
