import sys
from analysis.speed_check import read_kit_bag
tr = read_kit_bag(sys.argv[1])
for name, pts in sorted(tr.items()):
    z0 = pts[0][3]
    def first(zh, after=0.0, up=True):
        for t, x, y, z in pts:
            if t > after and ((z - z0 >= zh) if up else (z - z0 <= zh)):
                return t
    a = first(10.0); b = first(40.0, a)
    c = first(25.0, b, up=False); c = first(30.0, c); d = first(65.0, c)
    print(name, "kit clock: 10->40 m in", round(b - a, 2), "s =", round(30 / (b - a), 2), "m/s;",
          "30->65 m in", round(d - c, 2), "s =", round(35 / (d - c), 2), "m/s")
