#include "SlackPropagation.h"

#include "ChargingCommon.h"

#include <cmath>
#include <map>
#include <stdexcept>

IloNumExpr model::slackPropagation(IloModel model, const EVCSP& data, const LPBound& lp,
                                   const std::vector<Intervals>& routes, IloIntExpr makespan,
                                   IloIntVar peak, IloNumExpr cost) {
    const IloEnv env = model.getEnv();
    IloNumExpr total(env, lp.slackConstant); // start with the LP bound
    const auto points = charging::pointBounds(data);
    std::map<int, const Intervals*> byId;
    for (const auto& route : routes) byId[route.vehicleId] = &route;

    // Build each period profile only once, and only when a nonzero multiplier needs it.
    struct Profile {
        IloIntExpr chargers, power, points;
        explicit Profile(IloEnv e) : chargers(e), power(e), points(e) {}
    };
    std::map<int, Profile> profiles;
    const auto profile = [&](int t) -> Profile& {
        auto found = profiles.find(t);
        if (found != profiles.end()) return found->second;
        auto& p = profiles.emplace(t, Profile(env)).first->second;
        for (const auto& route : routes) {
            p.chargers += IloOverlapLength(env, route.I, t, t + 1, 0);
            for (const auto& J : route.J) {
                for (IloInt ell = 0; ell < J.getSize(); ++ell) {
                    const IloIntExpr occupied = IloOverlapLength(env, J[ell], t, t + 1, 0);
                    p.power += data.W[ell + 1] * occupied;
                    p.points += (ell + 1) * occupied;
                }
            }
        }
        return p;
    };
    const IloInt horizon = data.last_charging_period;
	// create its slack and add its weighted contribution to the total
    for (const auto& term : lp.slacks) {
        if (!std::isfinite(term.weight) || term.weight <= 0.0)
            throw std::runtime_error("Invalid weighted-slack multiplier");
        if (term.kind == BoundRow::ObjectiveFloor) {
            // Keep this slack as a real expression; CP has no continuous decision variables.
            total += term.weight * IloMax(cost - term.rhs, 0.0);
            continue;
        }
        IloIntExpr activity(env);
        IloInt maximumSlack = 0;
        switch (term.kind) {
        case BoundRow::Energy:
            activity = byId.at(term.id)->energy;
            maximumSlack = horizon * data.W.back();
            break;
        case BoundRow::PointRequirement:
            activity = byId.at(term.id)->points;
            maximumSlack = horizon * static_cast<IloInt>(data.W.size() - 1);
            break;
        case BoundRow::Duration:
            activity = IloSizeOf(byId.at(term.id)->I);
            maximumSlack = horizon;
            break;
        case BoundRow::Adjustments: {
            const auto& blocks = byId.at(term.id)->B;
            activity -= 1;
            for (IloInt k = 0; k < blocks.getSize(); ++k) activity += IloPresenceOf(env, blocks[k]);
            maximumSlack = data.N;
            break;
        }
        case BoundRow::Completion:
            activity = IloEndOf(byId.at(term.id)->I) - makespan;
            maximumSlack = horizon;
            break;
        case BoundRow::Chargers:
            activity = profile(term.id).chargers;
            maximumSlack = data.B;
            break;
        case BoundRow::Grid:
            activity = profile(term.id).power;
            maximumSlack = data.maxPower;
            break;
        case BoundRow::PointCapacity:
            activity = profile(term.id).points;
            maximumSlack = static_cast<IloInt>(points.capacity);
            break;
        case BoundRow::Peak:
            activity = profile(term.id).power - peak;
            maximumSlack = data.maxPower;
            break;
        case BoundRow::MakespanBound:
            activity = makespan - 1;
            maximumSlack = horizon;
            break;
        case BoundRow::PeakBound:
            activity = peak;
            maximumSlack = data.maxPower;
            break;
        default:
            throw std::runtime_error("Unknown weighted-slack row");
        }
        if (std::abs(term.rhs - std::round(term.rhs)) > 1e-7)
            throw std::runtime_error("Nonintegral RHS for integer slack");
        const IloInt rhs = static_cast<IloInt>(std::llround(term.rhs));
        IloIntVar slack(env, 0, maximumSlack);
        model.add(slack == (term.lower ? IloIntExpr(activity - rhs) : IloIntExpr(rhs - activity)));
        total += term.weight * slack;
    }
    return total;
}
