"""Build three cumulative-profile data files from merged results and reference TXT files.

Run: python tools/prepare_integration_plot.py
Optional: --results PATH_TO_MERGED_RESULTS --output PATH_TO_DATA
No experiment results are modified; Python's standard library is sufficient.
"""
import argparse
from bisect import bisect_right
import csv
from decimal import Decimal
import hashlib
import math
from pathlib import Path
from cost_plot_references import load_cost_references

ROOT = Path(__file__).resolve().parents[1]
ALPHAS = ("1.0", "0.85", "0.7")
METHODS = ("MIP", "CP", "CP-LP", "CP-SR", "CP-E")
REFERENCE_METHODS = (*METHODS, "CP-S", "CP-R")
LIMIT = 300.0
TIME_MIN = 0.01
GAP_MIN, GAP_MAX = 1e-4, 100.0  # percentages, as in the power/strengthening plot
DIVIDER, ZERO_GAP, POSITIVE_GAP = 0.5, 0.535, 0.57
ROUNDING = Decimal("0.001")  # two independently rounded three-decimal values


def check(condition, message):
    if not condition:
        raise ValueError(message)


def number(text):
    return None if text == "NA" else Decimal(text)


def read_table(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream, delimiter="\t"))
    names = [row["Instance"] for row in rows]
    check(len(rows) == len(set(names)) == 112, f"Expected 112 unique instances: {path}")
    for row in rows:
        check(row["Objective_type"] == "costs", f"Wrong objective: {path}")
        check(row["Status"] in {"Optimal", "Feasible", "Unknown"}, f"Unexpected status: {path}")
        time = number(row["Time_s"])
        check(time is not None and time.is_finite() and time >= 0, f"Invalid time: {path}")
        obj, lb = number(row["Objective"]), number(row["LB"])
        check(obj is None or (obj.is_finite() and obj > 0), f"Invalid objective: {path}")
        check(lb is None or lb.is_finite(), f"Invalid lower bound: {path}")
        check((obj is not None) == (row["Status"] != "Unknown"), f"Status/objective conflict: {path}")
        if obj is not None and lb is not None:
            check(lb <= obj + ROUNDING, f"LB exceeds objective: {path}, {row['Instance']}")
        if row["Status"] == "Optimal":
            gap = number(row["Gap_pct"])
            check(gap is not None and gap <= Decimal("0.0105"), f"Optimal gap too large: {path}")
            check(lb is not None and (obj - lb) <= obj * Decimal("0.0001") + ROUNDING,
                  f"Optimal bound inconsistent: {path}, {row['Instance']}")
    return rows


def time_x(time):
    return DIVIDER * math.log10(max(time, TIME_MIN) / TIME_MIN) / math.log10(LIMIT / TIME_MIN)


def gap_x(gap):
    if gap == 0:
        return ZERO_GAP
    check(0 < gap <= GAP_MAX, f"LB gap outside plotting range: {gap}")
    return POSITIVE_GAP + (1 - POSITIVE_GAP) * math.log10(max(gap, GAP_MIN) / GAP_MIN) / math.log10(GAP_MAX / GAP_MIN)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, default=ROOT / "results")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    source = args.results.resolve()
    output = args.output or source / "integration/data"
    # Snapshot every source result, including those not used by this figure.
    hashes = {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in source.rglob("results-*.txt")}
    reference_values, reference_sources = load_cost_references(source)
    reference_hashes = {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in reference_sources}
    report = [
        "Data: current merged TXT results; CP-SR is the revised additive combination.",
        "Reference: minimum feasible Objective across all seven integration methods",
        "and weakened MIP/CP (same adjustable-power problem, baseline tariffs, N=3).",
        "Validated makespan-schedule costs supply references for R201-50/R205-50 at alpha=1.0.",
        "Supplemental references do not change cost-run objectives, feasibility or solved counts.",
        "Times: Time_s as reported, including LP/bound preparation for extensions.",
        "Solved: Optimal status within 300 seconds and the configured 0.01% tolerance.",
        "Unsolved: added only in the gap region, including runs without an incumbent.",
        "LB gap (%): 100 * max(0, reference - LB) / reference.",
        "Missing references/bounds stay outside the gap curves and are listed below.",
        "Time: log 0.01--300 -> x 0--0.5. Zero gap: x=0.535.",
        "Positive gap: log 0.0001--100% -> x 0.57--1; values below the floor are listed.",
        "Only negative gaps within 0.001 objective units (TXT rounding) may be clipped.",
        "",
        "alpha method feasible solved gap_added no_ref no_LB final_count",
    ]
    canonical = None
    output.mkdir(parents=True, exist_ok=True)
    for alpha in ALPHAS:
        directory = source / "03-Arc-Flow-Based-Propagation/costs" / f"alpha-{alpha}"
        tables = {m: read_table(directory / f"results-{m}.txt") for m in REFERENCE_METHODS}
        weak = [read_table(source / "02-Strengthening/without" / f"alpha-{alpha}/costs/results-{m}.txt")
                for m in ("MIP", "CP")]
        names = [row["Instance"] for row in tables["MIP"]]
        if canonical is None:
            canonical = names
        for rows in [*tables.values(), *weak]:
            check([r["Instance"] for r in rows] == canonical, f"Instance order mismatch: alpha {alpha}")
        references = [reference_values[alpha, name] for name in names]
        events = {}
        solved_counts = {}
        for method in METHODS:
            times, gaps, missing_ref, missing_lb = [], [], [], []
            for row, reference in zip(tables[method], references):
                name, time = row["Instance"], float(row["Time_s"])
                solved = row["Status"] == "Optimal" and time <= LIMIT
                if solved:
                    times.append(time)
                    if time < TIME_MIN:
                        report.append(f"TIME FLOOR {alpha} {method} {name} {time}")
                    continue
                if row["Status"] == "Optimal":
                    report.append(f"OPTIMAL AFTER LIMIT {alpha} {method} {name} {time}")
                lb = number(row["LB"])
                if reference is None:
                    missing_ref.append(name)
                elif lb is None:
                    missing_lb.append(name)
                else:
                    difference = reference - lb
                    check(difference >= -ROUNDING, f"LB exceeds reference: {alpha}/{method}/{name}")
                    if difference < 0:
                        report.append(f"ROUNDING CLIP {alpha} {method} {name} {difference}")
                    gap = float(100 * max(Decimal(0), difference) / reference)
                    gaps.append(gap)
                    if 0 < gap < GAP_MIN:
                        report.append(f"GAP FLOOR {alpha} {method} {name} {gap}")
            # Quantize once, so identical x coordinates are counted consistently.
            events[method] = sorted(round(time_x(t), 12) for t in times) + sorted(round(gap_x(g), 12) for g in gaps)
            solved_counts[method] = len(times)
            check(len(times) + len(gaps) + len(missing_ref) + len(missing_lb) == 112, "Lost instance")
            report.append(f"{alpha} {method} {sum(r['Objective'] != 'NA' for r in tables[method])} "
                          f"{len(times)} {len(gaps)} {len(missing_ref)} {len(missing_lb)} {len(events[method])}")
            for label, missing in [("NO REFERENCE", missing_ref), ("NO LB", missing_lb)]:
                if missing:
                    report.append(f"{label} {alpha} {method}: {', '.join(missing)}")
        xs = sorted({0.0, DIVIDER, ZERO_GAP, POSITIVE_GAP, 1.0, *(x for e in events.values() for x in e)})
        lines = ["x " + " ".join(METHODS)]
        # A zero-count anchor preserves an immediate step for sub-0.01-second runs.
        if any(0.0 in e for e in events.values()):
            lines.append("0.000000000000 " + " ".join("0" for _ in METHODS))
        for x in xs:
            counts = [bisect_right(events[m], x) for m in METHODS]
            if x == DIVIDER:
                check(counts == [solved_counts[m] for m in METHODS], "Wrong time-limit counts")
            lines.append(f"{x:.12f} " + " ".join(map(str, counts)))
        (output / f"alpha-{alpha}.dat").write_text("\n".join(lines) + "\n", encoding="ascii")
    for path, before in hashes.items():
        check(hashlib.sha256(path.read_bytes()).hexdigest() == before, f"Source changed: {path}")
    for path, before in reference_hashes.items():
        check(hashlib.sha256(path.read_bytes()).hexdigest() == before, f"Reference changed: {path}")
    report.extend(["", "Reference source SHA256 hashes:",
                   *(f"{h}  {p.relative_to(source).as_posix()}" for p, h in reference_hashes.items())])
    report.append(f"\nPASS: all {len(hashes)} source TXT files unchanged; 15 curves checked.")
    (output.parent / "summary.txt").write_text("\n".join(report) + "\n", encoding="ascii")
    print("\n".join(report))


if __name__ == "__main__":
    main()
