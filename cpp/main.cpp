#include "model/EVCSP.h"
#include "model/CP.h"
#include "model/MIP.h"

#include <exception>
#include <iostream>
#include <string>

int main(int argc, char* argv[]) {
    try {
        if (argc < 2 || argc > 4) {
            std::cerr << "Usage: CP-for-EVCSP <instance> [MILP|CP|CP-LP|CP-S|CP-R|CP-SR|CP-E] [makespan|costs]\n"
                      << "Defaults: MILP, makespan\n"
                      << "CP-LP: initial LP bound; CP-S: slack-based; CP-R: route-based propagation\n"
                      << "CP-SR: additive slack-based and route-based propagation, sharing one LP solve\n"
                      << "CP-E: embedded propagation with forward/backward path labels\n"
                      << "All methods support both objectives.\n"
                      << "Example: CP-for-EVCSP C207-25 CP-S costs\n";
            return 1;
        }
        const std::string solver = argc >= 3 ? argv[2] : "MILP";
        if (solver != "MILP" && solver != "CP" && solver != "CP-LP"
            && solver != "CP-S" && solver != "CP-R" && solver != "CP-SR" && solver != "CP-E") {
            std::cerr << "Solver must be MILP, CP, CP-LP, CP-S, CP-R, CP-SR or CP-E.\n";
            return 1;
        }
        const std::string objective = argc >= 4 ? argv[3] : "makespan";
        if (objective != "makespan" && objective != "costs") {
            std::cerr << "Objective must be makespan or costs.\n";
            return 1;
        }
        const auto method = solver == "CP-LP" ? model::BoundMethod::InitialLP
                          : solver == "CP-S" ? model::BoundMethod::Slack
                          : solver == "CP-R" ? model::BoundMethod::Route
                          : solver == "CP-SR" ? model::BoundMethod::Combined
                          : solver == "CP-E" ? model::BoundMethod::Embedded
                          : model::BoundMethod::None;

        // reads the instance
        model::EVCSP instance(argv[1]);
        instance.printSummary(std::cout);

        // solves the instance
        const model::ChargingResult result = solver == "MILP"
            ? model::solveMIP(instance, objective)
            : model::solveCP(instance, objective, constants::TimeLimitSeconds, true, method);
        model::printChargingSolution(std::cout, instance, result, solver, objective);
        model::appendChargingResult(instance, result, solver, objective);
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "Error: " << ex.what() << '\n';
        return 1;
    }
}
