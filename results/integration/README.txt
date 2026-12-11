OVERLEAF: upload only figure.tex and the data folder, inside integration/.
The integration-overleaf.zip archive contains exactly these four files.
All three figures share the updated power-strengthening/preamble.tex.
Load it once before \begin{document}:
  \input{power-strengthening/preamble.tex}
It defines all paper colors; no separate integration preamble is needed.
The saved figure now uses solid curves and 1.5pt filled markers, repeating
every 50 data rows, as agreed. The cumulative step curves are retained.

At the figure location:
  \input{integration/figure.tex}

Uses the same pgfplots/groupplots setup as the power-strengthening figure.

REGENERATE (local; no solver, no external Python packages):
  python tools/prepare_integration_plot.py
The script reads results result/reference TXT files and checks all 15 curves.
CP+SR uses the completed revised additive implementation; CP+E is the new run.
References include all seven integration methods and weakened MIP/CP, since
these solve the same adjustable-power problem with the same parameters.
At alpha=1.0, R201-50 and R205-50 use validated costs of saved MIP makespan
schedules from references/cost-reference-schedules.txt. All curves now end
at 112. These references never turn an unknown cost run into a feasible or
optimal one; the time-region curves and primal performance are unchanged.
tools/cost_plot_references.py supplies the same reference pool to all cost
figures. To regenerate the supplemental references from saved logs, run:
Zero LB gaps appear just after the divider. Positive gaps use a logarithmic
scale (0.0001%--100%); running time uses 0.01--300 seconds.
The script lists missing references/bounds, clipped rounding discrepancies,
and any values below the plotting floors; it never counts timeouts as solved.
All reported running times are used as stored in the TXT results.
