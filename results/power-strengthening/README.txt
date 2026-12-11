POWER / STRENGTHENING FIGURE

Upload this folder together with integration/ and contributions/.
Load preamble.tex once in the paper preamble; it defines the shared palette.
Insert the figure with \input{power-strengthening/figure.tex}.
The saved figure includes the latest 1.5pt filled markers and row headings.
Solid/dashed lines still distinguish the two experimental configurations.
The four data files and their schema are unchanged by the styling update.

Regenerate from the repository root:
  python tools/prepare_power_strengthening_plot.py

Python standard library only. Keep cost_plot_references.py and
prepare_integration_plot.py beside the script. No JSON inputs or solver calls.
All inputs are published result/reference TXT files under results.
The supplemental reference generation is documented in ../references/README.txt.

The power comparison uses the same 249 fixed-feasible instance-alpha pairs.
Fixed and adjustable cost references are separate. The strengthening study
uses all 336 pairs and common references across with/without configurations.
Adjustable-power cost references are shared with the integration and
contribution figures. They include the two saved makespan-schedule costs.

All original time curves and solved-at-300-second counts are retained.
All curves now reach their full sample sizes in the gap region, including
unknown runs when a valid LB and feasible reference are available.
summary.txt records counts and final gap means (shift 0.1%).
