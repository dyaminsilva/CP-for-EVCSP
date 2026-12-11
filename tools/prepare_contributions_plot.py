"""Prepare paired primal/dual improvements from merged results and reference TXT files.

Run: python tools/prepare_contributions_plot.py
Optional: --results PATH_TO_MERGED_RESULTS --output PATH_TO_CONTRIBUTIONS
Standard library only. No solver calls and no changes to input results.
"""
import argparse
import csv
from decimal import Decimal
import hashlib
import math
from pathlib import Path
from cost_plot_references import load_cost_references

ROOT = Path(__file__).resolve().parents[1]
ALPHAS = ("1.0", "0.85", "0.7")
STRATEGIES = ("S", "R", "SR", "E")
PAIRED = ("CP-LP", *("CP-" + s for s in STRATEGIES))
REFERENCE_METHODS = ("MIP", "CP", *PAIRED)
BAND = Decimal("0.01")  # percentage points, not a fraction
ROUNDING = Decimal("0.001")  # two independently rounded TXT values


def check(condition, message):
    if not condition:
        raise ValueError(message)


def number(value):
    return None if value == "NA" else Decimal(value)


def read_table(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream, delimiter="\t"))
    names = [r["Instance"] for r in rows]
    check(len(names) == len(set(names)) == 112, f"Expected 112 unique instances: {path}")
    for r in rows:
        context = f"{path}: {r['Instance']}"
        check(r["Objective_type"] == "costs", f"Wrong objective: {context}")
        check(r["Status"] in {"Optimal", "Feasible", "Unknown"}, f"Unexpected status: {context}")
        obj, lb, time = (number(r[k]) for k in ("Objective", "LB", "Time_s"))
        check(time is not None and time.is_finite() and time >= 0, f"Invalid time: {context}")
        check(obj is None or obj.is_finite() and obj > 0, f"Invalid objective: {context}")
        check(lb is None or lb.is_finite() and lb >= 0, f"Invalid LB: {context}")
        check((obj is not None) == (r["Status"] != "Unknown"), f"Status/objective conflict: {context}")
        check(obj is None or lb is None or lb <= obj + ROUNDING, f"LB exceeds UB: {context}")
        if r["Status"] == "Optimal":
            check(lb is not None and obj - lb <= obj * Decimal("0.0001") + ROUNDING,
                  f"Optimality tolerance exceeded: {context}")
    return rows


def gap(row, reference, metric):
    value = number(row["Objective" if metric == "primal" else "LB"])
    difference = value - reference if metric == "primal" else reference - value
    check(difference >= -ROUNDING, "Bound conflicts with reference")
    return 100 * max(Decimal(0), difference) / reference


def coordinates(deltas, center):
    """Signed log x; deterministic vertical stacking separates nearby markers."""
    placed, result = [], {}
    offsets = [0.] + [sign * j * .09 for j in range(1, 5) for sign in (1, -1)]
    outside = [(i, math.copysign(1 + math.log10(float(abs(d) / BAND)), float(d)))
               for i, d in enumerate(deltas) if abs(d) > BAND]
    for i, x in sorted(outside, key=lambda p: (p[1], p[0])):
        nearby = [(px, py) for px, py in placed if abs(x - px) < .17]
        def clearance(y):
            return min((((x - px) / .17) ** 2 + ((y - py) / .16) ** 2
                        for px, py in nearby), default=math.inf)
        chosen = next((y for y in offsets if clearance(y) >= 1), None)
        if chosen is None:
            chosen = max(offsets, key=clearance)
        result[i] = (x, center + chosen)
        placed.append((x, chosen))
    return result


def write_data(path, metric, keys, tables, refs, deltas, near, missing_refs):
    points = {s: coordinates(deltas[s], 3 - j) for j, s in enumerate(STRATEGIES)}
    fields = ["alpha", "instance", "reference", "LP", *STRATEGIES]
    fields += [name + s for s in STRATEGIES for name in ("delta", "x", "y")]
    fields += ["n", "missing_refs", *("near" + s for s in STRATEGIES)]
    lines = ["# Final additive CP-SR and CP-E; data derived only from merged TXT results.",
             "# Deltas are gap reductions in percentage points; coordinates are pretransformed.",
             "# Near-zero points have nan coordinates and are counted in row 0 summary columns.",
             " ".join(fields)]
    column = "Objective" if metric == "primal" else "LB"
    for i, key in enumerate(keys):
        row = [*key, str(refs[key]), tables["CP-LP"][key][column]]
        row += [tables["CP-" + s][key][column] for s in STRATEGIES]
        for s in STRATEGIES:
            x, y = points[s].get(i, (math.nan, math.nan))
            row += [f"{deltas[s][i]:.12f}", f"{x:.12f}", f"{y:.12f}"]
        row += ([str(len(keys)), str(missing_refs), *(str(near[s]) for s in STRATEGIES)]
                if i == 0 else ["nan"] * 6)
        lines.append(" ".join(row))
    path.write_text("\n".join(lines) + "\n", encoding="ascii")
    # Re-read the export: each paired observation is plotted or counted exactly once.
    with path.open() as stream:
        exported = list(csv.DictReader((line for line in stream if not line.startswith("#")), delimiter=" "))
    check(len(exported) == len(keys), "Export lost observations")
    for s in STRATEGIES:
        plotted = sum(r["x" + s] != "nan" for r in exported)
        check(plotted + near[s] == len(keys), f"Export count mismatch: {metric}/{s}")
        check(all(-3.3 < float(r["x" + s]) < 4.15 for r in exported if r["x" + s] != "nan"),
              "Data exceed current TikZ x limits; adjust figure limits explicitly")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, default=ROOT / "results")
    parser.add_argument("--output", type=Path, help="Output folder (contains data/ and summary.txt)")
    args = parser.parse_args()
    source = args.results.resolve()
    output = (args.output or source / "contributions").resolve()
    hashes = {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in source.rglob("results-*.txt")}
    refs, reference_sources = load_cost_references(source)
    reference_hashes = {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in reference_sources}
    tables, ordered, inputs, clipping = {m: {} for m in PAIRED}, [], [], []
    canonical = None
    for alpha in ALPHAS:
        paths = {m: source / "03-Arc-Flow-Based-Propagation/costs" / f"alpha-{alpha}" / f"results-{m}.txt"
                 for m in REFERENCE_METHODS}
        paths.update({"weak-" + m: source / "02-Strengthening/without" / f"alpha-{alpha}/costs/results-{m}.txt"
                      for m in ("MIP", "CP")})
        batch = {m: read_table(p) for m, p in paths.items()}
        inputs.extend(paths.values())
        if canonical is None:
            canonical = [r["Instance"] for r in batch["MIP"]]
        for rows in batch.values():
            check([r["Instance"] for r in rows] == canonical, f"Mismatched instance order at alpha {alpha}")
        for i, name in enumerate(canonical):
            key = (alpha, name)
            ordered.append(key)
            for method in PAIRED:
                tables[method][key] = batch[method][i]
            for method, rows in batch.items():
                row = rows[i]
                check((row["EVs"], row["Charging_horizon"]) ==
                      (batch["MIP"][i]["EVs"], batch["MIP"][i]["Charging_horizon"]), "Instance metadata mismatch")
                lb = number(row["LB"])
                if refs[key] is not None and lb is not None:
                    check(lb <= refs[key] + ROUNDING, f"LB exceeds best reference: {key}/{method}")
                    if lb > refs[key]:
                        clipping.append(f"{alpha}/{name}/{method}: {lb - refs[key]}")
    feasible = {m: {k for k in ordered if tables[m][k]["Objective"] != "NA"} for m in PAIRED}
    common = set.intersection(*feasible.values())
    no_ref = [k for k in ordered if refs[k] is None]
    no_lb = [k for k in ordered if refs[k] is not None and any(tables[m][k]["LB"] == "NA" for m in PAIRED)]
    selected = {
        "primal": [k for k in ordered if k in common],
        "dual": [k for k in ordered if k not in no_ref and k not in no_lb],
    }
    report = [
        "FINAL ADDITIVE CP+SR / CP+E: paired cost-bound improvements",
        "336 instance-alpha pairs; alpha = 1.0, 0.85, 0.7; 300-second runs.",
        "Inputs: merged-results TXT only; never earlier maximum-of-bounds CP-WS-MC files.",
        "Reference = best feasible Objective across the seven integration methods and weakened MIP/CP.",
        "Also includes validated makespan-schedule costs for R201-50/R205-50 at alpha=1.0.",
        "Supplemental references never change a cost run's objective, status, time or feasibility.",
        "This is the same reference pool as prepare_integration_plot.py.",
        "UB gap = 100*(UB-reference)/reference; LB gap = 100*max(0,reference-LB)/reference.",
        "Delta = gap(CP+LP) - gap(strategy), in percentage points.",
        "Improved: Delta > 0.01; near-zero: |Delta| <= 0.01; deteriorated: Delta < -0.01.",
        "Exact equality below means equal gaps at the precision of the published TXT values.",
        "Primal: common feasible intersection of CP+LP, CP+S, CP+R, CP+SR and CP+E.",
        "Dual: common valid-LB/reference intersection, including runs without feasible solutions.",
        "Small negative LB gaps are clipped only within 0.001 objective units of TXT rounding.",
        "",
        "method feasible gained_vs_LP lost_vs_LP net_vs_LP",
    ]
    for m in PAIRED:
        gained, lost = feasible[m] - feasible["CP-LP"], feasible["CP-LP"] - feasible[m]
        report.append(f"{m} {len(feasible[m])} {len(gained)} {len(lost)} {len(gained)-len(lost)}")
    report += ["", "metric method n improved near_zero deteriorated exactly_equal min_delta_pp max_delta_pp"]
    data = output / "data"
    data.mkdir(parents=True, exist_ok=True)
    for metric, keys in selected.items():
        check(keys, f"No eligible {metric} comparisons")
        deltas, near = {}, {}
        for s in STRATEGIES:
            ds = [gap(tables["CP-LP"][k], refs[k], metric) - gap(tables["CP-" + s][k], refs[k], metric) for k in keys]
            improved = sum(d > BAND for d in ds)
            near[s] = sum(abs(d) <= BAND for d in ds)
            worse = sum(d < -BAND for d in ds)
            check(improved + near[s] + worse == len(keys), "Classification lost observations")
            report.append(f"{metric} CP-{s} {len(keys)} {improved} {near[s]} {worse} "
                          f"{sum(d == 0 for d in ds)} {min(ds):.9f} {max(ds):.9f}")
            deltas[s] = ds
        write_data(data / (metric + ".dat"), metric, keys, tables, refs, deltas, near, len(no_ref))
    for label, keys in [("Missing feasible reference", no_ref), ("Missing paired lower bound", no_lb),
                        ("Excluded from common primal comparison", [k for k in ordered if k not in common])]:
        report += ["", f"{label}: {len(keys)}", *(f"  {a}/{n}" for a, n in keys)]
    report += ["", f"Rounding-clipped lower bounds: {len(clipping)}", *clipping, "", "Input SHA256 hashes:"]
    report += [f"{hashes[p]}  {p.relative_to(source).as_posix()}" for p in inputs]
    report += [f"{reference_hashes[p]}  {p.relative_to(source).as_posix()}" for p in reference_sources if p not in inputs]
    check(all(hashlib.sha256(p.read_bytes()).hexdigest() == h for p, h in hashes.items()), "An input result changed")
    check(all(hashlib.sha256(p.read_bytes()).hexdigest() == h for p, h in reference_hashes.items()), "A reference source changed")
    report.append(f"\nPASS: {len(inputs)} input tables; all {len(hashes)} result TXT files unchanged; eight distributions checked.")
    text = "\n".join(report) + "\n"
    (output / "summary.txt").write_text(text, encoding="ascii")
    print(text)


if __name__ == "__main__":
    main()
