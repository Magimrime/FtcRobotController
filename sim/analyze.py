"""Quick summary of a sim matrix: python sim/analyze.py <results-folder> [group-by columns...]

Prints pass counts, average points, how many runs touched a HIVE leg or crossed the midline, and the
closest approach to a leg, per group (default: opmode).

Extra group-by names that are not CSV columns:
  case        the interference2 case (the name without opmode / alliance / start)
  ingredient  one row per kind of trouble a chaos run had switched on (a run counts once per ingredient),
              plus a row "(none)" for runs with nothing extra
"""
import csv
import re
import sys
from collections import defaultdict

folder = sys.argv[1]
keys = sys.argv[2:] or ["opmode"]
rows = list(csv.DictReader(open(folder + "/summary.csv", encoding="utf-8")))


def case_of(r):
    m = re.match(r"Auto\d-int2-(?:red|blue)-(?:near|far)-(.*)", r["name"])
    return m.group(1) if m else r["name"]


groups = defaultdict(list)
for r in rows:
    if "ingredient" in keys:
        toks = [t for t in r.get("ingredients", "-").split("+") if t and t != "-"] or ["(none)"]
        for tok in toks:
            groups[tuple((tok if k == "ingredient" else case_of(r) if k == "case" else r[k]) for k in keys)].append(r)
    else:
        groups[tuple((case_of(r) if k == "case" else r[k]) for k in keys)].append(r)
print("%-52s %5s %5s %7s %5s %5s %8s %5s" % (" / ".join(keys), "runs", "pass", "avgpts", "leg", "mid", "minLegIn", "obj"))
for g, rs in sorted(groups.items()):
    n = len(rs)
    p = sum(r["result"].startswith("PASS") for r in rs)
    pts = sum(int(r["points"]) for r in rs) / n
    leg = sum(int(r["leg_hits"]) > 0 for r in rs)
    mid = sum(int(r["midline_fouls"]) > 0 for r in rs)
    clear = min(float(r["leg_clear"]) for r in rs)
    obj = sum(int(r["obj_hits"]) > 0 for r in rs)
    print("%-52s %5d %5d %7.1f %5d %5d %8.1f %5d" % (" / ".join(g), n, p, pts, leg, mid, clear, obj))
