# EV charging scheduling

C++ implementation for *Arc-Flow-Based Reduced-Cost Propagation in Constraint Programming for Electric Vehicle Charging Scheduling* by Daniel Yamín and Willem-Jan van Hoeve. Given fixed vehicle routes, the models schedule charging to minimize makespan or total charging cost (electricity and peak demand).

The [112 baseline instances and their scaled variants](instances/README.txt) build on the multigraph routing benchmark of Yamín, Desaulniers, and Mendoza ([INFORMS Journal on Computing, 2025](https://doi.org/10.1287/ijoc.2023.0404)). The vehicle routes are fixed to those obtained in their adjustable-power study ([Les Cahiers du GERAD, G-2026-63](https://www.gerad.ca/en/papers/G-2026-63)).

## Methods

- **MIP:** arc-flow mixed-integer formulation.
- **CP:** interval-based constraint programming.
- **CP-LP:** initial arc-flow LP bound.
- **CP-S:** slack-based propagation.
- **CP-R:** route-based propagation.
- **CP-SR:** combined slack-based and route-based propagation.
- **CP-E:** embedded propagation.

The paper denotes these CP extensions by CP+LP, CP+S, CP+R, CP+SR, and CP+E, respectively.

All methods support costs and makespan. Additional valid inequalities and bounds are enabled by default.

## Build and run

Requires C++20 and IBM ILOG CPLEX Optimization Studio (CPLEX, CP Optimizer, and Concert). Run from the project root.

**Linux:** The default Studio directory is `/opt/ibm/ILOG/CPLEX_Studio221`. To use another installation, set `CPLEX_STUDIO_DIR` before building.

```sh
bash build_linux.sh
./CP-for-EVCSP C101-25 CP-SR costs
```

The command syntax is `CP-for-EVCSP <instance> [MILP|CP|CP-LP|CP-S|CP-R|CP-SR|CP-E] [makespan|costs]`. Defaults are `MILP` and `makespan`. Use `C101-25` for the baseline or include the folder, e.g., `alpha-0.85/C101-25` or `alpha-0.7/C101-25`. Each run prints a schedule if one is found and appends a row to `results-<method>.txt`.

## Experiment settings and results

Solver parameters are defined in [cpp/CONSTANTS.h](cpp/CONSTANTS.h). Results from the paper are available in [results/](results/).

## License

The source code and scripts are available under the [MIT License](LICENSE).
