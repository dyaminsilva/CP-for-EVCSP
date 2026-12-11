"""Rebuild the tariff sensitivity table from the published TXT results."""
import argparse
import csv
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
METHODS = ("MIP", "CP", "CP-LP", "CP-SR")
SETTINGS = ("costs-flat", "costs-moderate", "costs-baseline")
LABELS = {"MIP": "Arc-flow MIP", "CP": "CP", "CP-LP": "CP+LP", "CP-SR": "CP+SR"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, default=ROOT / "results")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    source = args.results / "04-Sensitivity"
    output = args.output or source
    values, canonical = {}, None
    summary = ["Tariff sensitivity: alpha=0.85, 112 instances per setting.",
               "Times are shifted geometric means (shift 1 second) of published Time_s values.",
               "All 112 runs are included, including runs reaching the time limit.",
               "Solved means Optimal status at the configured 0.01% tolerance.", "",
               "setting method n feasible solved SGM_time_s"]
    for setting in SETTINGS:
        for method in METHODS:
            path = source / setting / ("results-" + method + ".txt")
            with path.open(encoding="utf-8-sig", newline="") as stream:
                rows = list(csv.DictReader(stream, delimiter="\t"))
            names = [r["Instance"] for r in rows]
            if len(names) != 112 or len(set(names)) != 112:
                raise ValueError("Expected 112 unique instances: " + str(path))
            if canonical is None:
                canonical = names
            if names != canonical or any(r["Objective_type"] != "costs" for r in rows):
                raise ValueError("Mismatched instances or objective: " + str(path))
            times = [float(r["Time_s"]) for r in rows]
            if any(not math.isfinite(t) or t < 0 for t in times):
                raise ValueError("Invalid time: " + str(path))
            mean = math.expm1(math.fsum(math.log1p(t) for t in times) / len(times))
            solved = sum(r["Status"] == "Optimal" for r in rows)
            feasible = sum(r["Objective"] != "NA" for r in rows)
            values[setting, method] = solved, mean
            summary.append(f"{setting} {method} 112 {feasible} {solved} {mean:.12f}")
    tex = [r"\begin{table}[tb]", r"\centering",
           r"\caption{Sensitivity to electricity tariffs",
           r"($\alpha=0.85$; 112 instances per setting).}",
           r"\label{t_sensitivity}", r"\footnotesize", r"\setlength{\tabcolsep}{3pt}",
           r"\begin{adjustbox}{max width=0.55\textwidth,center}", r"\begin{tabular}{l*{6}{r}}",
           r"\toprule", r"& \multicolumn{2}{c}{$(2,2,2)$}",
           r"& \multicolumn{2}{c}{$(1.5,2,2.5)$}", r"& \multicolumn{2}{c}{$(1,2,3)$} \\",
           r"\cmidrule(lr){2-3}\cmidrule(lr){4-5}\cmidrule(lr){6-7}",
           r"Approach & Solved & Time (s) & Solved & Time (s) & Solved & Time (s) \\", r"\midrule"]
    for method in METHODS:
        entries = [LABELS[method]]
        for setting in SETTINGS:
            solved, mean = values[setting, method]
            entries += [str(solved), f"{mean:.1f}"]
        tex.append(" & ".join(entries) + r" \\")
        if method == "MIP":
            tex.append(r"\midrule")
    tex += [r"\bottomrule", r"\end{tabular}", r"\end{adjustbox}", r"\end{table}"]
    output.mkdir(parents=True, exist_ok=True)
    (output / "table-sensitivity.tex").write_text("\n".join(tex) + "\n", encoding="ascii")
    (output / "summary.txt").write_text("\n".join(summary) + "\n", encoding="ascii")
    print("\n".join(summary))


if __name__ == "__main__":
    main()
