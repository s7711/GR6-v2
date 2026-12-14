"""Compare maps cell by cell on the same frames (Ben, 2026-12-13: is a gap a
hard place, or a hole in one map that another map covers?).

Reads the per-cell counts gaps.py --out wrote for each map (same input
frames), cells of CELL_M squares x heading sectors. A cell is poor for a
map when under POOR_PCT of its frames gave a usable fix. Prints the cells
every map finds poor (hard places), the ones only some maps find poor
(holes another map fills), and the frame-weighted totals.

Usage: gaps_compare.py <cells.json> <cells.json> [...] [--min-frames N]
"""
import argparse
import json
from pathlib import Path

POOR_PCT = 50.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cells", nargs="+", type=Path)
    ap.add_argument("--min-frames", type=int, default=5, help="ignore cells with fewer frames than this")
    a = ap.parse_args()
    runs = [json.loads(p.read_text()) for p in a.cells]
    names = [p.stem for p in a.cells]
    sectors = runs[0]["sectors"]
    keys = set(runs[0]["cells"])
    for r in runs[1:]:
        keys &= set(r["cells"])
    keys = sorted(k for k in keys if runs[0]["cells"][k][0] >= a.min_frames)

    def pct(r, k):
        n, u = r["cells"][k]
        return 100.0 * u / n

    hard, holes = [], []
    for k in keys:
        poor = [pct(r, k) < POOR_PCT for r in runs]
        if all(poor):
            hard.append(k)
        elif any(poor):
            holes.append(k)
    frames = sum(runs[0]["cells"][k][0] for k in keys)
    print(f"{len(keys)} cells with >= {a.min_frames} frames ({frames} frames); poor = under {POOR_PCT:g} % usable")
    for name, r in zip(names, runs):
        n_poor = [k for k in keys if pct(r, k) < POOR_PCT]
        print(f"  {name}: usable {r['summary']['usable_pct']:.0f} %, time in gaps > 2 s {r['summary']['time_in_gaps_over_2s_pct']:.0f} %, "
              f"gaps > 3 s {r['summary']['gaps_over_3s']}, longest {r['summary']['longest_s']:.1f} s; "
              f"poor cells {len(n_poor)} ({sum(runs[0]['cells'][k][0] for k in n_poor)} frames)")
    print(f"poor for every map (hard places): {len(hard)} cells, {sum(runs[0]['cells'][k][0] for k in hard)} frames")
    print(f"poor for some maps only (holes another map fills): {len(holes)} cells, "
          f"{sum(runs[0]['cells'][k][0] for k in holes)} frames")
    print("cell (N, E m; heading sector deg): frames, usable % per map")
    for label, ks in (("hard", hard), ("hole", holes)):
        for k in sorted(ks, key=lambda k: -runs[0]["cells"][k][0])[:15]:
            n, e, s = (int(x) for x in k.split(","))
            cm = runs[0]["cell_m"]
            print(f"  {label} {n * cm:6.1f} {e * cm:6.1f}  {s * 360 // sectors:3d}: {runs[0]['cells'][k][0]:3d}  "
                  + "  ".join(f"{pct(r, k):3.0f}%" for r in runs))


if __name__ == "__main__":
    main()
