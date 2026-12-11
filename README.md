# EV charging scheduling

C++ implementation for *Arc-Flow-Based Reduced-Cost Propagation in Constraint Programming for Electric Vehicle Charging Scheduling* by Daniel Yamín and Willem-Jan van Hoeve. Given fixed vehicle routes, the models schedule charging to minimize makespan or total charging cost (electricity and peak demand).

The [112 baseline instances](instances/README.txt) build on the multigraph routing benchmark of Yamín, Desaulniers, and Mendoza ([INFORMS Journal on Computing, 2025](https://doi.org/10.1287/ijoc.2023.0404)). The vehicle routes are fixed to those obtained in their adjustable-power study ([Les Cahiers du GERAD, G-2026-63](https://www.gerad.ca/en/papers/G-2026-63)).

## Methods

- **MIP:** arc-flow mixed-integer formulation.
- **CP:** interval-based constraint programming.
- **CP-LP:** CP with the initial LP objective bound only.
- **CP-S:** CP-LP with slack-based propagation.
- **CP-R:** CP-LP with route-based propagation using modified-cost expressions on the charging intervals.
- **CP-SR:** CP-LP with additive slack and route contributions, sharing one LP solve and counting the LP bound once.
- **CP-E:** CP-LP with embedded propagation: full charging networks and forward/backward path labels in CP.

The paper denotes these CP extensions by CP+LP, CP+S, CP+R, CP+SR, and CP+E, respectively.

All methods support costs and makespan. Additional valid inequalities and bounds are enabled by default.

All CP variants share the model in [CP.cpp](cpp/model/CP.cpp); LP-based variants share [LPBound.cpp](cpp/model/LPBound.cpp). Slack, route, and embedded propagation are implemented in [SlackPropagation.cpp](cpp/model/SlackPropagation.cpp), [RoutePropagation.cpp](cpp/model/RoutePropagation.cpp), and [EmbeddedPropagation.cpp](cpp/model/EmbeddedPropagation.cpp), respectively. CP-SR reuses the slack and route expressions in CP.cpp.

## Build and run

Requires C++20 and IBM ILOG CPLEX Optimization Studio (CPLEX, CP Optimizer, and Concert). Run from the project root.

**Linux:** The default Studio directory is `/opt/ibm/ILOG/CPLEX_Studio221`. To use another installation, set `CPLEX_STUDIO_DIR` before building.

```sh
bash build_linux.sh
./CP-for-EVCSP C101-25 MILP costs
./CP-for-EVCSP C101-25 CP costs
./CP-for-EVCSP C101-25 CP-LP costs
./CP-for-EVCSP C101-25 CP-S costs
./CP-for-EVCSP C101-25 CP-R costs
./CP-for-EVCSP C101-25 CP-SR costs
./CP-for-EVCSP C101-25 CP-E costs
./CP-for-EVCSP C101-25 CP makespan
./CP-for-EVCSP C101-25 CP-S makespan
./CP-for-EVCSP C101-25 CP-R makespan
```

The command syntax is `CP-for-EVCSP <instance> [MILP|CP|CP-LP|CP-S|CP-R|CP-SR|CP-E] [makespan|costs]`. Defaults are `MILP` and `makespan`. The instance name resolves to `instances/<instance>.txt`. Each run prints a schedule if one is found and appends a row to `results-<method>.txt`.

## Experiment settings and results

Solver parameters are defined in [cpp/CONSTANTS.h](cpp/CONSTANTS.h). The final paper results are available in [results/](results/README.md): 81 instance-level TXT tables, figure data and TikZ code, the tariff sensitivity table, and model-size counts from the final CP+SR and CP+E runs.

CP running time includes optimization and numerical bound preparation. For LP-based variants, the initial LP solve and bound preparation are both reported and deducted from the CP search budget. This includes CP-R's conversion of modified arc costs into interval coefficients and CP-E's numerical network preparation. Model construction, extraction, and final schedule recovery are excluded. CP-R obtains its route-cost lower bounds from the optimal primal LP solution, without shortest- or longest-path calculations.

## Reproduce the figures and summaries

Run these commands from the repository root with Python 3.8 or later. They read the published TXT files; no solver, JSON files, or external Python packages are needed.

```sh
python tools/prepare_power_strengthening_plot.py
python tools/prepare_integration_plot.py
python tools/prepare_contributions_plot.py
python tools/prepare_sensitivity_table.py
python tools/prepare_model_size_summary.py
```

The scripts regenerate derived data and summaries without changing the instance-level results. See [results/FIGURES-OVERLEAF.txt](results/FIGURES-OVERLEAF.txt) for including the figures in LaTeX. Running-time means use shift 1 second; model-size means use shift 1 variable or constraint. Both use all observations in the corresponding comparison.

## License

The source code and scripts are available under the [MIT License](LICENSE).
