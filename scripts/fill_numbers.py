#!/usr/bin/env python3
"""Fills the numbers in README.md from docs/results/. Standard library only.

    py -3.12 scripts/fill_numbers.py          # fill them in
    py -3.12 scripts/fill_numbers.py --check  # fail if the README is out of date

A marker looks like  <!--n:key-->VALUE<!--/n-->.
"""
import json
import pathlib
import re
import statistics
import sys

from figures import RES, ROOT, rows, tally, wilson


def values():
    run = json.loads((RES / "run.json").read_text(encoding="utf-8"))
    out = {
        "run.seed": run["result"]["seed"],
        "run.radius": f'{run["learned"]["turn_radius"]:.1f}',
        "run.true_radius": f'{run["learned"]["true_turn_radius"]:.1f}',
        "run.brake": f'{run["learned"]["brake"]:.1f}',
    }
    both = []
    for name in ("empty", "traffic"):
        r = rows(f"{name}.jsonl")
        both += r
        n = tally(r)
        km = sum(x["drive_m"] for x in r) / 1000
        arrived = [x for x in r if x["outcome"] == "arrived"]
        lo, hi = wilson(n["arrived"], len(r))
        hits = [x["contact"] for x in r if x["outcome"] == "contact"]
        out.update({
            f"{name}.runs": len(r),
            f"{name}.arrived": n["arrived"],
            f"{name}.refused": n["refused"],
            f"{name}.lost": n["lost"],
            f"{name}.contacts": n["contact"],
            f"{name}.share": f'{100 * n["arrived"] / len(r):.0f}%',
            f"{name}.interval": f"{100 * lo:.0f} to {100 * hi:.0f}%",
            f"{name}.km": f"{km:.0f}",
            f"{name}.km_per_contact": f"{km / len(hits):.0f}" if hits else "none",
            f"{name}.speed": f'{3.6 * sum(x["drive_m"] for x in arrived) / sum(x["drive_s"] for x in arrived):.0f}',
            f"{name}.hard": f'{1000 * sum(x["hard_brakes"] for x in arrived) / sum(x["drive_m"] for x in arrived):.0f}',
            f"{name}.worst": f'{3.6 * max((h["closing"] for h in hits), default=0):.0f}',
            f"{name}.worst_own": f'{3.6 * max((h["ego_speed"] for h in hits), default=0):.0f}',
            f"{name}.avoidable": sum(1 for h in hits if h["blame"] == "avoidable"),
        })
    met = [x for x in both if x["drive_s"] > 0]
    out["meet.runs"] = len(both)
    out["meet.learned"] = len(met)
    out["meet.minutes"] = f'{statistics.median(x["learn_s"] for x in met) / 60:.0f}'
    out["meet.contacts"] = sum(1 for x in both if x["outcome"] == "contact" and x["drive_s"] == 0)
    out["ops.peak"] = f'{max(x["ops_peak"] for x in both):,}'
    return out


def main():
    nums = values()
    doc = ROOT / "README.md"
    text = doc.read_text(encoding="utf-8")
    missing = [k for k in re.findall(r"<!--n:([\w.]+)-->", text) if k not in nums]
    if missing:
        sys.exit(f"fill_numbers: no value for {sorted(set(missing))}")
    new = re.sub(r"<!--n:([\w.]+)-->.*?<!--/n-->", lambda m: f"<!--n:{m[1]}-->{nums[m[1]]}<!--/n-->", text)
    if "--check" in sys.argv:
        sys.exit("fill_numbers: README.md is out of date" if new != text else 0)
    doc.write_text(new, encoding="utf-8", newline="\n")
    print(f"fill_numbers: {len(re.findall('<!--n:', text))} filled")
    if "--list" in sys.argv:
        for k, v in nums.items():
            print(f"{k:26} {v}")


if __name__ == "__main__":
    main()
