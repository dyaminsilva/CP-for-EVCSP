"""Summarize final cost-run CP model sizes using shifted geometric means (shift 1)."""
import argparse
import csv
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ALPHAS = ("1.0", "0.85", "0.7")
METHODS = ("CP-SR", "CP-E")


def shifted_mean(values):
    return math.expm1(math.fsum(math.log1p(v) for v in values) / len(values))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, default=ROOT / "results")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    source = args.results / "03-Arc-Flow-Based-Propagation"
    with (source / "model-sizes.txt").open(encoding="ascii", newline="") as stream:
        rows = list(csv.DictReader(stream, delimiter="\t"))
    keys = [(r["Alpha"], r["Instance"], r["Method"]) for r in rows]
    expected = []
    for alpha in ALPHAS:
        with (source / "costs" / ("alpha-" + alpha) / "results-CP-SR.txt").open() as stream:
            names = [r["Instance"] for r in csv.DictReader(stream, delimiter="\t")]
        if len(names) != 112 or len(set(names)) != 112:
            raise ValueError("Expected 112 unique instances per alpha")
        expected += [(alpha, name, method) for name in names for method in METHODS]
    if keys != expected:
        raise ValueError("Model-size observations are missing, duplicated, or out of order")
    for row in rows:
        if any(int(row[column]) <= 0 for column in ("Variables", "Constraints")):
            raise ValueError("Model sizes must be positive integers")
    means = {}
    report = ["Model sizes reported by CP Optimizer in the final 300-second cost runs.",
              "112 instances at each alpha=1.0,0.85,0.7; 336 paired observations per approach.",
              "CP-SR is the final additive combination; CP-E is the final embedded formulation.",
              "SGM(x) = exp(mean(log(x+1))) - 1; shift 1 variable or constraint.",
              "Ratios compare the two approach-specific SGMs (not totals or mean ratios).", "",
              "method n variables_SGM constraints_SGM"]
    for method in METHODS:
        selected = [r for r in rows if r["Method"] == method]
        means[method] = [shifted_mean([int(r[c]) for r in selected]) for c in ("Variables", "Constraints")]
        report.append(f"{method} {len(selected)} {means[method][0]:.9f} {means[method][1]:.9f}")
    ratios = [e / sr for e, sr in zip(means["CP-E"], means["CP-SR"])]
    report += ["", f"CP-E / CP-SR: variables {ratios[0]:.9f}; constraints {ratios[1]:.9f}.",
               f"Rounded comparison: {ratios[0]:.1f} times as many variables and {ratios[1]:.1f} times as many constraints."]
    output = args.output or source / "model-size-summary.txt"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text("\n".join(report) + "\n", encoding="ascii")
    print("\n".join(report))


if __name__ == "__main__":
    main()
