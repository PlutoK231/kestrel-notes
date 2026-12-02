"""
gateways.py - T11 part B 3b / T12 Review 2 item 3 (Dev 2): Stage 1's relay layout for the two-sortie
mission (`mission.relays: gateways`), as a plan variant to compare with the column relays.

  * Two GATEWAYS hover at fixed points that never move: (GCS x + dx_m, +-dy_m) at the work height.
  * A LINK of L relays sits at equal fractions of the straight line from the PIVOT to the line's
    west-end surveyor, alternating between the OUT layer and the work height (as Stage 1's layers),
    so neighbours never bunch when the link is short.
  * The pivot is the gateway on the line's side; while the line crosses the middle (|y| < band_m) the
    anchor slides smoothly from one gateway to the other (no jump).

GatewayGeo has the interface of mission.chain.Chain / conductor.columns.ColumnGeo, so the relay
agents (sortie.py relay_target), the planner's routes and its checks use it unchanged:
  points(end_xy, n) -> [(x, y, z)] for ranks 0..n-1 (0, 1 = the -y and +y gateways, then the link
                       nearest-first). n = N - 1 (one relay lost): the gateways stay, the link has one
                       relay fewer, re-spaced evenly (a lost gateway is not modelled here: the
                       survivors re-rank and the other gateway's place is flown; reported, T12-13)
  point(end_xy, rank, n), path(end_xy), s_min(path), hops(end_xy, n), n

search_gateways(...) picks the smallest L for which, at every line position, every radio hop (3D,
GCS antenna -> pivot gateway -> link -> west-end surveyor, and GCS -> each gateway) is at most
spacing_margin x R_COMM (one link relay lost: hop_margin x R_COMM) and every pair of relays (and the
west-end surveyor) is at least R_SAFE + layers.margin_m apart in 3D (as the column search).
"""
import math


class GatewayGeo:

    def __init__(self, fence, gcs_xyz, gw, link_n, zs_link, alt, band_m, pads=(), pad_clear_m=30.0):
        from types import SimpleNamespace
        self.gcs = tuple(float(v) for v in gcs_xyz)
        self.gw = [tuple(float(v) for v in g) for g in gw]          # [(x, y, z) of -y, +y gateway]
        self.link_n = int(link_n)
        self.zs_link = list(zs_link)                                  # heights, alternating
        self.alt = float(alt)
        self.band = float(band_m)
        self.pads = [tuple(p) for p in pads]
        self.pad_clear_m = float(pad_clear_m)
        self.paths = SimpleNamespace(fence=fence)
        self.n = 2 + self.link_n

    def anchor(self, ey):
        f = max(-1.0, min(1.0, ey / self.band)) if self.band > 0 else (1.0 if ey >= 0 else -1.0)
        (xa, ya, za), (xb, yb, zb) = self.gw
        return (xa + (xb - xa) * (f + 1) / 2, ya + (yb - ya) * (f + 1) / 2, za + (zb - za) * (f + 1) / 2)

    def pivot(self, ey):
        return self.gw[1] if ey >= 0 else self.gw[0]

    def link(self, end_xy, L):
        ex, ey = float(end_xy[0]), float(end_xy[1])
        ax, ay, _ = self.anchor(ey)
        return [(ax + (ex - ax) * (k + 1) / (L + 1), ay + (ey - ay) * (k + 1) / (L + 1),
                 float(self.zs_link[k % len(self.zs_link)])) for k in range(L)]

    def points(self, end_xy, n):
        L = max(0, n - 2)
        return list(self.gw) + self.link(end_xy, L)

    def point(self, end_xy, rank, n):
        return self.points(end_xy, n)[rank]

    def path(self, end_xy):
        ey = float(end_xy[1])
        pts = [self.gcs[:2], self.pivot(ey)[:2]] + [p[:2] for p in self.link(end_xy, self.link_n)] + [tuple(end_xy[:2])]
        out = []
        for p in pts:
            if not out or math.dist(out[-1], p) > 0.5:
                out.append(tuple(p))
        return out

    def s_min(self, path):
        return 0.0

    def hops(self, end_xy, n):
        ey = float(end_xy[1])
        L = max(0, n - 2)
        lk = self.link(end_xy, L)
        a = self.anchor(ey)
        g = min(self.gw, key=lambda q: math.dist(q[:2], a[:2]))           # the gateway the link starts at
        chain = [self.gcs, g] + lk + [tuple(end_xy[:2]) + (self.alt,)]
        hs = [math.dist(p, q) for p, q in zip(chain, chain[1:])]
        hs += [math.dist(self.gcs, q) for q in self.gw]
        return hs


def search_gateways(cfg, params, gcs_xyz, x_near, y_turn, fence, pads=()):
    """The smallest link (L relays) that keeps every rule at every line position; returns a GatewayGeo,
    or raises ValueError."""
    g = cfg.get("gateways") or {}
    alt = float(cfg["survey_alt_m"])
    out = float(cfg.get("transit_out_alt_m", alt - 24.0))
    r = float(params["R_COMM"])
    hop = float(cfg["planner"].get("spacing_margin") or cfg["planner"]["hop_margin"]) * r
    hop1 = float(cfg["planner"]["hop_margin"]) * r
    sep = float(params["R_SAFE"]) + float((cfg.get("layers") or {}).get("margin_m", 4.0))   # as the layers / columns
    gx = gcs_xyz[0] + float(g.get("dx_m", 55.0))
    dy = float(g.get("dy_m", 40.0))
    zg = float(g.get("z_m") or alt)
    gw = [(gx, gcs_xyz[1] - dy, zg), (gx, gcs_xyz[1] + dy, zg)]
    zs = [out, alt] if abs(out - alt) >= sep - 1e-9 else [alt]
    band = float(g.get("band_m", 60.0))
    ys = [y_turn * k / 20.0 for k in range(-20, 21)]
    for L in range(1, int(g.get("max_link", 10)) + 1):
        geo = GatewayGeo(fence, gcs_xyz, gw, L, zs, alt, band, pads)
        ok = True
        for y in ys:
            end = (x_near, y)
            if max(geo.hops(end, geo.n)) > hop + 1e-9 or max(geo.hops(end, geo.n - 1)) > hop1 + 1e-9:
                ok = False
                break
            pts = geo.points(end, geo.n) + [(x_near, y, alt)]
            if any(math.dist(p, q) < sep - 1e-9 for i, p in enumerate(pts) for q in pts[i + 1:]):
                ok = False
                break
            if fence is not None and not all(fence.route_inside([p[:2]]) for p in pts):
                ok = False
                break
        if ok:
            return geo
    raise ValueError(f"no gateway layout with up to {g.get('max_link', 10)} link relays keeps every rule")
