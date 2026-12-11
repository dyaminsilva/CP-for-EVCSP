CONTRIBUTIONS FIGURE (final additive CP+SR and CP+E)

Upload only these three files, preserving the contributions/ folder:
  contributions/figure.tex
  contributions/data/primal.dat
  contributions/data/dual.dat

All three figures share the updated power-strengthening/preamble.tex.
Load it once before \begin{document}:
  \input{power-strengthening/preamble.tex}
It provides pgfplots/groupplots/calc and all global colors, including
SColor=4ECB8D, RColor=FF73B6, SRColor=C701FF and EColor=008DFF.

At the figure location:
  \input{contributions/figure.tex}

Regenerate locally, from the repository root:
  python tools/prepare_contributions_plot.py
No solver, JSON result files or external Python packages are needed.
An alternative input folder can be supplied with --results PATH.
Only result and reference TXT files in results are read by the plotter.
The shared reference file is references/cost-reference-schedules.txt. It adds
validated costs of saved MIP makespan schedules for R201-50/R205-50 at alpha=1.
All cost plotters share tools/cost_plot_references.py. Keep that module beside
the plotting scripts when moving them to another folder.

The script updates both data files and summary.txt. Figure counts and sample
sizes are read from the data automatically; no manual edits are needed.
summary.txt reports feasibility gains/losses versus CP+LP, all classifications,
exactly equal gaps at TXT precision, exclusions, rounding and source hashes.

The reference pool matches the integration figure: all seven integration
methods plus weakened MIP/CP, solving the same adjustable-power cost problem.
Primal comparisons use a single common feasible intersection across CP+LP,
CP+S, CP+R, CP+SR and CP+E. Dual comparisons include feasible and unknown runs
with valid lower bounds and references. Missing cases are listed explicitly.
There are now 311 primal pairs and 336 dual pairs. Supplemental references
do not change any cost-run incumbent, feasible/optimal count, or running time.
Near-zero means |gap reduction| <= 0.01 percentage points, not exact equality.
UB gap = 100*(UB-best)/best. LB gap = 100*max(0,best-LB)/best.
Differences are gap(CP+LP)-gap(strategy); positive is better.

Data files retain instance/alpha keys, reference objectives, final bounds,
actual differences and plotting coordinates. Near-zero observations have
nan coordinates and appear in the central counts instead of as markers.
Summary columns are populated in row 0 only. Outside the band, the signed
log transform is sign(delta)*(1+log10(abs(delta)/0.01)). Deterministic vertical
offsets separate overlapping markers and have no numerical interpretation.
The script checks all counts, axis limits and unchanged result-file hashes.
