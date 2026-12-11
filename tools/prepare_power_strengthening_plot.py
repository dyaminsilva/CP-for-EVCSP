"""Build four power/strengthening panels from merged TXT results and references.

Run: python tools/prepare_power_strengthening_plot.py
Standard library only; no solver calls or changes to experiment results.
"""
import argparse
from bisect import bisect_right
import csv
from decimal import Decimal
import hashlib
import math
from pathlib import Path
from cost_plot_references import load_cost_references
from prepare_integration_plot import time_x, gap_x, LIMIT, DIVIDER, ZERO_GAP, POSITIVE_GAP, ROUNDING

ROOT = Path(__file__).resolve().parents[1]
ALPHAS = ("1.0", "0.85", "0.7")
METHODS = ("MIP", "CP")
CONFIGS = {"power": ("fixed", "adjustable"), "strengthening": ("with", "without")}
FOLDERS = {"power": "01-Fixed-vs-Adjustable", "strengthening": "02-Strengthening"}
COLUMNS = ("MIP_solid", "MIP_dashed", "CP_solid", "CP_dashed")
EXPECTED = {"power-makespan": (249, 243, 249, 248), "power-costs": (249, 226, 198, 4),
            "strengthening-makespan": (330, 291, 324, 107), "strengthening-costs": (309, 214, 7, 6)}


def check(ok, message):
    if not ok:
        raise ValueError(message)


def number(value):
    return None if value == "NA" else Decimal(value)


def read_table(path, objective):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream, delimiter="\t"))
    check(len(rows) == len({r["Instance"] for r in rows}) == 112, "Invalid instance list: " + str(path))
    for row in rows:
        obj, lb, time = (number(row[k]) for k in ("Objective", "LB", "Time_s"))
        check(row["Objective_type"] == objective, "Wrong objective: " + str(path))
        check(time is not None and time.is_finite() and time >= 0, "Invalid time")
        check((obj is not None) == (row["Status"] in ("Optimal", "Feasible")), "Status/objective mismatch")
        check(obj is None or obj.is_finite() and obj > 0, "Invalid objective")
        check(lb is None or lb.is_finite(), "Invalid bound")
        if row["Status"] == "Optimal":
            check(lb is not None and obj - lb <= obj * Decimal("0.0001") + ROUNDING, "Optimality check failed")
    return rows


def sgm(values):
    return .1 * math.expm1(math.fsum(math.log1p(x / .1) for x in values) / len(values)) if values else math.nan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, default=ROOT / "results")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    source = args.results.resolve()
    output = args.output or source / "power-strengthening/data"
    hashes = {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in source.rglob("results-*.txt")}
    cost_refs, ref_sources = load_cost_references(source)
    hashes.update({p: hashlib.sha256(p.read_bytes()).hexdigest() for p in ref_sources})
    tables, canonical = {}, None
    for study, configurations in CONFIGS.items():
        for config in configurations:
            for objective in ("makespan", "costs"):
                for method in METHODS:
                    table = {}
                    for alpha in ALPHAS:
                        path = source / FOLDERS[study] / config / f"alpha-{alpha}" / objective / f"results-{method}.txt"
                        rows = read_table(path, objective)
                        names = [r["Instance"] for r in rows]
                        if canonical is None:
                            canonical = names
                        check(names == canonical, "Instance order mismatch: " + str(path))
                        table.update({(alpha, r["Instance"]): r for r in rows})
                    tables[study, config, objective, method] = table
    # Confirm duplicate baseline results represent exactly the same runs.
    for objective in ("makespan", "costs"):
        for method in METHODS:
            check(tables["power", "adjustable", objective, method] == tables["strengthening", "with", objective, method],
                  "Baseline copies differ")
    keys = [(a, n) for a in ALPHAS for n in canonical]
    fixed = tables["power", "fixed", "makespan", "MIP"]
    selected = [k for k in keys if fixed[k]["Objective"] != "NA"]
    check(len(selected) == 249, "Fixed-feasible subset changed")
    check(selected == [k for k in keys if tables["power", "fixed", "costs", "MIP"][k]["Objective"] != "NA"],
          "Fixed feasibility differs between objectives")
    report = ["Power/strengthening: current merged TXT results only.",
              "Time region counts only Optimal runs within 300 s; other runs enter the LB-gap region.",
              "Adjustable-power costs use the shared reference pool, including two validated makespan schedules.",
              "Fixed-power references are separate; makespan references are common across comparable configurations.",
              "Supplemental references never change primal outcomes or optimality status.",
              "Gap means use shift 0.1%; UB gaps include only runs with feasible solutions.",
              "Zero gaps at x=0.535; positive gaps below 0.0001% at x=0.57; negative rounding <=0.001 clipped.",
              "", "panel method configuration n feasible solved final_count UB_SGM_pct LB_SGM_pct"]
    output.mkdir(parents=True, exist_ok=True)
    for study, configs in CONFIGS.items():
        panel_keys = selected if study == "power" else keys
        for objective in ("makespan", "costs"):
            panel = study + "-" + objective
            events, solved_counts = {}, []
            for method in METHODS:
                for ci, config in enumerate(configs):
                    column = method + ("_solid" if ci == 0 else "_dashed")
                    times, gaps, ub_gaps, lb_gaps = [], [], [], []
                    rows = tables[study, config, objective, method]
                    for key in panel_keys:
                        row = rows[key]
                        if objective == "costs" and not (study == "power" and config == "fixed"):
                            reference = cost_refs[key]
                        else:
                            ref_configs = (config,) if study == "power" else configs
                            values = [number(tables[study, c, objective, m][key]["Objective"]) for c in ref_configs for m in METHODS]
                            reference = min(v for v in values if v is not None)
                        obj, lb = number(row["Objective"]), number(row["LB"])
                        check(reference is not None and lb is not None, "Missing reference/bound: " + str((panel, column, key)))
                        check(lb <= reference + ROUNDING, "LB exceeds reference: " + str((panel, column, key)))
                        lg = float(100 * max(Decimal(0), reference - lb) / reference)
                        lb_gaps.append(lg)
                        if obj is not None:
                            check(obj >= reference - ROUNDING, "UB below reference")
                            ub_gaps.append(float(100 * max(Decimal(0), obj - reference) / reference))
                        if row["Status"] == "Optimal" and float(row["Time_s"]) <= LIMIT:
                            times.append(float(row["Time_s"]))
                        else:
                            gaps.append(lg)
                    events[column] = sorted(round(time_x(t), 12) for t in times) + sorted(round(gap_x(g), 12) for g in gaps)
                    solved_counts.append(len(times))
                    check(len(events[column]) == len(panel_keys), "Lost observations")
                    report.append(f"{panel} {method} {config} {len(panel_keys)} {len(ub_gaps)} {len(times)} "
                                  f"{len(events[column])} {sgm(ub_gaps):.9f} {sgm(lb_gaps):.9f}")
            check(tuple(solved_counts) == EXPECTED[panel], "Solved counts differ from paper: " + panel)
            xs = sorted({0., DIVIDER, ZERO_GAP, POSITIVE_GAP, 1., *(x for e in events.values() for x in e)})
            lines = ["x " + " ".join(COLUMNS)]
            if any(0. in e for e in events.values()):
                lines.append("0.000000000000 0 0 0 0")
            for x in xs:
                counts = [bisect_right(events[c], x) for c in COLUMNS]
                if x == DIVIDER:
                    check(counts == solved_counts, "Incorrect divider counts")
                lines.append(f"{x:.12f} " + " ".join(map(str, counts)))
            (output / (panel + ".dat")).write_text("\n".join(lines) + "\n", encoding="ascii")
    check(all(hashlib.sha256(p.read_bytes()).hexdigest() == h for p, h in hashes.items()), "Source changed")
    report.append("\nPASS: all 16 curves match paper cutoff counts; no missing reference/bound or changed result TXT.")
    (output.parent / "summary.txt").write_text("\n".join(report) + "\n", encoding="ascii")
    print("\n".join(report))


if __name__ == "__main__":
    main()
