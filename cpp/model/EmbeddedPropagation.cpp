#include "EmbeddedPropagation.h"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace {

// Selected arcs and forward/backward path labels for one EV.
struct Path {
    IloBoolVarArray y;
    IloIntExprArray forward, backward;
};

// Extend a reachable label along a selected arc; otherwise return the sentinel.
IloIntExpr extend(IloBoolVar y, IloIntExpr label, IloInt weight, IloInt omega) {
    // Compact arithmetic selection, supported by CP Optimizer 22.1.0 and 22.1.1.
    IloIntExpr active((y == 1) && (label < omega));
    return omega + active * (label + weight - omega);
}

} // namespace

IloNumExpr model::embeddedPropagation(IloModel model, const LPBound& lp,
                                      const std::vector<Intervals>& routes, double& preparationTime) {
    const IloEnv env = model.getEnv();
    preparationTime = 0.0;
    if (lp.routes.empty()) return IloNumExpr(env, 0.0);
    const auto start = std::chrono::steady_clock::now();
    // Quantize costs with a compensated tolerance to preserve the lower bound.
    const double scale = 1.0 / constants::Precision;
    constexpr double roundingTolerance = 1e-6; // in scaled cost units

    // Compensate for the upward rounding allowance on every selected path.
    // A path uses one source arc and at most one outgoing arc per time period.
    double roundingAllowance = 0.0;
    for (const auto& route : lp.routes) {
        const int maxPathArcs = (route.sink - 1) / route.levels + 1;
        roundingAllowance += maxPathArcs * roundingTolerance;
    }
    const IloInt constant = static_cast<IloInt>(
        std::floor(lp.constant * scale - roundingAllowance));
    struct Network {
        std::vector<std::vector<int>> incoming, outgoing;
        std::vector<IloInt> weights;
        IloInt omega = 1;
    };
    std::vector<Network> networks(lp.routes.size());
    for (std::size_t r = 0; r < lp.routes.size(); ++r) {
        const auto& route = lp.routes[r];
        auto& network = networks[r];
        network.incoming.resize(route.sink + 1);
        network.outgoing.resize(route.sink + 1);
        for (std::size_t a = 0; a < route.arcs.size(); ++a) {
            const auto& arc = route.arcs[a];
            network.incoming[arc.to].push_back(static_cast<int>(a));
            network.outgoing[arc.from].push_back(static_cast<int>(a));
            const double weight = std::floor(arc.cost * scale + roundingTolerance);
            if (!std::isfinite(weight) || std::abs(weight) >= IloIntMax / 4.0 - network.omega)
                throw std::runtime_error("Network label range exceeds CP integer limits");
            network.weights.push_back(static_cast<IloInt>(weight));
            network.omega += std::abs(network.weights.back());
        }
    }
    preparationTime = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

    IloIntVar bound(env, 0, IloIntMax); // scaled objective bound
    std::vector<Path> paths;
    paths.reserve(lp.routes.size());
    IloIntExpr total(env, constant); // starts at the scaled constant K
    for (std::size_t r = 0; r < lp.routes.size(); ++r) {
        // Arc-selection variables and forward/backward labels for this EV.
        const auto& route = lp.routes[r];
        paths.push_back({IloBoolVarArray(env), IloIntExprArray(env, route.sink + 1),
                        IloIntExprArray(env, route.sink + 1)});
        auto& path = paths.back();
        const auto& incoming = networks[r].incoming;
        const auto& outgoing = networks[r].outgoing;
        const auto& weights = networks[r].weights;
        const IloInt omega = networks[r].omega;
        for (std::size_t a = 0; a < route.arcs.size(); ++a)
            path.y.add(IloBoolVar(env));
        // Unit flow selects one charging path, using the arc-flow formulation's arcs.
        for (int v = 0; v <= route.sink; ++v) {
            IloIntExpr in(env), out(env);
            for (int a : incoming[v]) in += path.y[a];
            for (int a : outgoing[v]) out += path.y[a];
            model.add(out - in == (v == 0 ? 1 : v == route.sink ? -1 : 0)); // flow constraints
            if (v > 0 && v < route.sink) {
                const int t = route.first + (v - 1) / route.levels;
                const int ell = (v - 1) % route.levels;
                IloIntExpr occupied(env);
                for (const auto& J : routes[r].J)
                    occupied += IloOverlapLength(env, J[ell], t, t + 1, 0);
                model.add(out == occupied); // links the path to the charging intervals
            }
        }
        // node numbers are topological: source, time-power nodes, then sink.
        path.forward[0] = IloIntExpr(env, 0); // cost of reaching the source is zero
        for (int v = 1; v <= route.sink; ++v) {
            IloIntExprArray candidates(env);
            for (int a : incoming[v]) {
                const auto& arc = route.arcs[a];
                candidates.add(extend(path.y[a], path.forward[arc.from], weights[a], omega));
            }
            path.forward[v] = candidates.getSize() ? IloIntExpr(IloMin(candidates)) : IloIntExpr(env, omega);
        }
        path.backward[route.sink] = IloIntExpr(env, 0); // cost of reaching the sink is zero
        for (int v = route.sink - 1; v >= 0; --v) {
            IloIntExprArray candidates(env);
            for (int a : outgoing[v]) {
                const auto& arc = route.arcs[a];
                candidates.add(extend(path.y[a], path.backward[arc.to], weights[a], omega));
            }
            path.backward[v] = candidates.getSize() ? IloIntExpr(IloMin(candidates)) : IloIntExpr(env, omega);
        }
        model.add(path.forward[route.sink] < omega); // the path must reach the sink
        total += path.forward[route.sink];
    }
    model.add(bound >= total); // global bound K + sum of vehicle path costs

    // Objective bound conditional on selecting each arc.
    for (std::size_t r = 0; r < lp.routes.size(); ++r) {
        IloIntExpr other(env, constant);
        for (std::size_t s = 0; s < lp.routes.size(); ++s)
            if (s != r) other += paths[s].forward[lp.routes[s].sink];
        for (std::size_t a = 0; a < lp.routes[r].arcs.size(); ++a) {
            const auto& arc = lp.routes[r].arcs[a];
            model.add(IloIfThen(env, paths[r].y[static_cast<IloInt>(a)] == 1,
                bound >= other + paths[r].forward[arc.from] + networks[r].weights[a] + paths[r].backward[arc.to]));
        }
    }
    return bound / scale; // original objective units
}
