"""Prints a batch written by `hh-bench batch --out FILE`, worst first, with a tally."""
import json, sys, collections
rows = [json.loads(l) for l in open(sys.argv[1], encoding="utf-8") if l.strip().endswith("}")]
order = ["contact", "stuck", "left", "timeout", "refused", "arrived"]
rows.sort(key=lambda r: (order.index(r["outcome"]), r["seed"]))
for r in rows:
    c = r.get("contact")
    extra = f"{c['what']} ego {c['ego_speed']} closing {c['closing']} {c['zone']} [{c.get('blame', '')}]" if c else r.get("refused", r["why"])
    print(f"{r['seed']:>5} {r['outcome']:<8} {r['progress']:>4.0f}/{r['goal']:<4.0f} learn {r['learn_s']:>3.0f}s drive {r['drive_s']:>4.0f}s {r['drive_m']:>5.0f}m top {r['top']:>4.1f}/{r['limit']:<4.1f} kerb {r['kerb_strikes']} cut {r['interventions']:>4} back {r['backups']} flip {r['flips']} hard {r['hard_brakes']:>2} | {extra}")
arr = [r for r in rows if r["outcome"] == "arrived"]
print(dict(collections.Counter(r["outcome"] for r in rows)))
if arr:
    print(f"arrived: mean speed {sum(r['drive_m'] for r in arr) / sum(r['drive_s'] for r in arr):.2f} m/s, hard brakes per km {1000 * sum(r['hard_brakes'] for r in arr) / sum(r['drive_m'] for r in arr):.1f}")
for key, unit in (("spent", "share of driving time"), ("braked_for", "hard brakes")):
    tot = collections.Counter()
    for r in rows:
        tot.update(r.get(key, {}))
    n = sum(tot.values()) or 1
    print(f"{unit}: " + ", ".join(f"{k} {100 * v / n:.0f}%" for k, v in tot.most_common(12)))
