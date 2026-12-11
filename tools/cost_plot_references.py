"""One reference pool for all baseline-tariff, adjustable-power cost figures."""
import csv
from decimal import Decimal

ALPHAS = ("1.0", "0.85", "0.7")
METHODS = ("MIP", "CP", "CP-LP", "CP-S", "CP-R", "CP-SR", "CP-E")


def load_cost_references(source):
    """Return {(alpha, instance): feasible cost} and all reference source paths.

    Supplemental costs only extend the reference pool. They are never copied
    into method results or used to declare a cost run feasible/optimal.
    """
    refs, sources = {}, []
    for alpha in ALPHAS:
        paths = [source / "03-Arc-Flow-Based-Propagation/costs" / f"alpha-{alpha}" / f"results-{m}.txt" for m in METHODS]
        paths += [source / "02-Strengthening/without" / f"alpha-{alpha}/costs/results-{m}.txt" for m in ("MIP", "CP")]
        for path in paths:
            sources.append(path)
            with path.open(encoding="utf-8-sig", newline="") as stream:
                rows = list(csv.DictReader(stream, delimiter="\t"))
            if len(rows) != 112 or len({r['Instance'] for r in rows}) != 112:
                raise ValueError("Invalid reference table: " + str(path))
            for row in rows:
                key = alpha, row["Instance"]
                refs.setdefault(key, None)
                if row["Objective"] != "NA":
                    value = Decimal(row["Objective"])
                    if row["Status"] not in ("Optimal", "Feasible") or not value.is_finite() or value <= 0:
                        raise ValueError("Invalid feasible reference: " + str(path))
                    refs[key] = min(refs[key], value) if refs[key] is not None else value
    supplemental = source / "references/cost-reference-schedules.txt"
    sources.append(supplemental)
    with supplemental.open(encoding="ascii", newline="") as stream:
        rows = list(csv.DictReader(stream, delimiter="\t"))
    if {(r["Alpha"], r["Instance"]) for r in rows} != {("1.0", "R201-50"), ("1.0", "R205-50")} or len(rows) != 2:
        raise ValueError("Missing/duplicate supplemental schedule references")
    for row in rows:
        key = row["Alpha"], row["Instance"]
        value = Decimal(row["Reference_cost"])
        if ((row["Power"], row["Tariffs"], row["N"], row["Period_minutes"]) != ("adjustable", "1,2,3", "3", "5")
                or not value.is_finite() or value <= 0
                or value != Decimal(row["TOU_cost"]) + Decimal(row["FRD_cost"])):
            raise ValueError("Invalid supplemental schedule reference")
        refs[key] = min(refs[key], value) if refs[key] is not None else value
    return refs, sources
