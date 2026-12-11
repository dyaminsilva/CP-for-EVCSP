SUPPLEMENTAL COST REFERENCES (not cost-optimization results)

cost-reference-schedules.txt contains the evaluated costs of two validated
MIP makespan schedules, for R201-50 and R205-50 at alpha=1.0. Neither schedule
is credited to any cost-minimization run. Cost-run feasibility, objectives,
status, running times and optimality counts are unchanged.

Original tariffs are (1,2,3), with period boundaries floor(T/3) and floor(2T/3).
Periods last 5 minutes. F=0.5*(5*T/60), with peak power measured in kW.
Both schedules have T=85 and peak=21.58728 kW. Their costs are:
  R201-50: TOU 307.618370 + FRD 76.454950 = 384.073320
  R205-50: TOU 307.618310 + FRD 76.454950 = 384.073260

The TXT includes the source-log and input paths and SHA256 hashes.
validation.txt records the independent schedule checks and cost components.
These are feasible reference values, not claims of an exact cost optimum.

Reproduce from the repository root (standard-library Python; no solves):
  python tools/prepare_contributions_plot.py
  python tools/prepare_integration_plot.py
  python tools/prepare_power_strengthening_plot.py

The three plotters use only TXT files under results. The common
tools/cost_plot_references.py module supplies identical adjustable-power,
baseline-tariff reference costs. Fixed-power reference costs remain separate.

The shared pool also includes all seven current integration approaches and
weakened MIP/CP. Near-zero contributions mean absolute paired gap reductions
no greater than 0.01 percentage points. The primal panel has 311 common
feasible cases; the dual panel now has all 336 cases.

No production source, instance or original/published result TXT is modified.
