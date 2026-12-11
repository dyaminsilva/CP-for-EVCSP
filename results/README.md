# Paper results

This folder contains the final instance-level TXT results used in the paper. Each result table contains the same 112 instances in paper order. The three charging-requirement factors are 1.0, 0.85, and 0.70.

- `01-Fixed-vs-Adjustable`: MIP and CP for both power configurations and objectives. The figure restricts each power comparison to the 249 instance-alpha pairs feasible under fixed power.
- `02-Strengthening`: MIP and CP with and without strengthening, for both objectives and all 336 instance-alpha pairs. The strengthened results reuse the adjustable-power baseline.
- `03-Arc-Flow-Based-Propagation`: cost results for MIP, CP, CP+LP, CP+S, CP+R, final additive CP+SR, and CP+E. `model-sizes.txt` contains the counts reported by CP Optimizer in the 336 final cost runs per method for CP+SR and CP+E, with the source-log SHA-256 hashes.
- `04-Sensitivity`: costs under flat, moderate, and baseline tariffs, at alpha=0.85. Baseline rows reuse the corresponding integration and power-comparison runs.

`Objective` is the final primal objective; `LB` is the final lower bound. `NA` denotes an unavailable value. `Optimal` means solved within the configured 0.01% tolerance. `Gap_pct` is the run's own primal-dual gap, not the reference-based LB gap used in the figures.

The experiments used a 300-second optimization budget and eight solver threads. For CP extensions, reported times and the budget include the initial LP solve and numerical bound preparation. Model construction, extraction, and final schedule recovery are excluded.

The figure folders contain TikZ code, data files, previews, and detailed calculation notes. From the repository root, regenerate the derived data and summaries with:

```sh
python tools/prepare_power_strengthening_plot.py
python tools/prepare_integration_plot.py
python tools/prepare_contributions_plot.py
python tools/prepare_sensitivity_table.py
python tools/prepare_model_size_summary.py
```

Python 3.8 or later and its standard library are sufficient. These commands read the published TXT files and do not run optimization experiments or change any result table. See `FIGURES-OVERLEAF.txt` for LaTeX instructions.

Running-time means use shift 1 second over all runs, including timeouts. Model-size means use shift 1 variable or constraint; the comparison divides the CP+E mean by the CP+SR mean. Gap means use shift 0.1%, with UB gaps restricted to runs with feasible solutions.

The shared reference pool for baseline-tariff cost figures includes the feasible costs in `references/cost-reference-schedules.txt`, evaluated from two saved makespan schedules. These references do not change any cost run's primal result, status, or time. Figure scripts report excluded cases, zero-gap handling, and rounding conventions in their summaries.
