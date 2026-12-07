"""Which guided matches survived triangulation, by Hamming distance band.
Usage: survival.py <map>   (a folder made by guided.py and triangulated)"""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import common  # noqa: E402
d = common.map_dir(sys.argv[1])
g, m = np.load(d / "tracks.npz"), np.load(d / "map.npz")
ham = g["obs_ham"]
kept = np.zeros(len(ham), bool); kept[m["obs_index"]] = True
alive = np.zeros(g["obs_track"].max() + 1, bool); alive[m["track_of_landmark"]] = True
on_alive = alive[g["obs_track"]]
print("Hamming    matches   kept%   kept% (on surviving landmarks)")
for lo, hi in ((0, 30), (31, 50), (51, 64), (65, 80), (81, 90), (91, 100)):
    s = (ham >= lo) & (ham <= hi)
    if s.sum():
        print(f"  {lo:3d}-{hi:3d}  {s.sum():8d}   {100 * kept[s].mean():5.1f}    {100 * kept[s & on_alive].sum() / max(1, (s & on_alive).sum()):5.1f}")
