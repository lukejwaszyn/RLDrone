"""Edit rldrone_frame.m output STLs without MATLAB.

The generator builds every printed part as stacked prism slabs, so a slab can be
rebuilt from its top cap: recover the 2D polygon, apply 2D edits (shapely), re-
triangulate (earcut) and extrude between the same z values. Untouched slabs are
copied as-is. Shells only touch (never overlap), same as the MATLAB output.

Rev G1 edit (Nov 29, MATLAB unavailable): only rev C hardware.
  hull: drop the two door screw posts, cut the battery-strap slots in the side
        walls, open the deck-screw holes into 4.3 mm peg holes.
  deck: fill the two deck-screw holes, add two 4 mm x 6 mm pegs.
Matches the rldrone_frame.m source (P.strap, P.peg, no door screws).

Rev G2 edit (Nov 29): motor-lead slots. G1 cut the 7 x 8 mm slot on the same
  rotational side of every arm, so the front-left and rear-right slots hit the
  core-wall fillet (0..4 mm clear). G2 cuts the mirror-image slot on those two
  arms (nose side of the front arm, tail side of the rear arm), top 8 mm of the band.

Rev G3 edit (Nov 30, after the first G1 hull was printed):
  - lead slots only on the front/back-facing side of each arm: refill the
    choked G1 cuts on the front-left / rear-right arms (band mirrored left-right)
  - tail antenna window 8 x 12 -> 13 x 13 mm (z 28.5..41.5), wall only
  - Pi M2.5 pilots 2.4 -> 2.6 mm with a 3.2 x 1 mm lead-in at the post tops

Usage: python slab_edit.py <stl dir>        G1 edits (run once on raw MATLAB output)
       python slab_edit.py <stl dir> g2     G2 lead slots on an already-G1 hull.stl
       python slab_edit.py <stl dir> g3     G3 on an already-G2 hull.stl
(needs numpy, shapely 2, mapbox_earcut)
"""
import struct, sys, os
import numpy as np
import shapely
from shapely.geometry import Polygon, Point, box
from shapely.ops import unary_union
import mapbox_earcut as earcut

EPS = 1e-4


def read_stl(p):
    b = open(p, "rb").read()
    n = struct.unpack("<I", b[80:84])[0]
    a = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return a["v"].astype(np.float64)


def write_stl(p, tris):
    tris = np.asarray(tris, dtype=np.float64)
    nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ln = np.linalg.norm(nrm, axis=1, keepdims=True); ln[ln == 0] = 1
    rec = np.zeros(len(tris), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["n"] = nrm / ln; rec["v"] = tris
    with open(p, "wb") as f:
        f.write(b"rldrone slab_edit".ljust(80, b" ")); f.write(struct.pack("<I", len(tris))); f.write(rec.tobytes())


def slab_index(tris):
    """Map each triangle to its slab (z0, z1). Caps: +z normal = top of slab ending there."""
    z = tris[:, :, 2]
    zmin, zmax = z.min(1), z.max(1)
    flat = (zmax - zmin) < EPS
    nz = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])[:, 2]
    side_iv = {(round(a, 3), round(b, 3)) for a, b in zip(zmin[~flat], zmax[~flat])}
    return zmin, zmax, flat, nz, sorted(side_iv)


def slab_polygon(tris, mask):
    polys = [Polygon(t[:, :2]) for t in np.round(tris[mask], 4)]
    polys = [p for p in polys if p.area > 1e-9]
    return shapely.make_valid(unary_union(polys)).buffer(0)


def prism(geom, z0, z1):
    out = []
    geoms = getattr(geom, "geoms", [geom])
    for g in geoms:
        if g.geom_type != "Polygon" or g.area < 1e-6:
            continue
        g = shapely.geometry.polygon.orient(g, 1.0)
        rings = [np.asarray(g.exterior.coords)[:-1]] + [np.asarray(r.coords)[:-1] for r in g.interiors]
        verts = np.vstack(rings)
        ends = np.cumsum([len(r) for r in rings]).astype(np.uint32)
        idx = earcut.triangulate_float64(verts, ends).reshape(-1, 3)
        for i, j, k in idx:
            a, b, c = verts[i], verts[j], verts[k]
            if np.cross(b - a, c - a) < 0:
                b, c = c, b
            out.append([[*a, z1], [*b, z1], [*c, z1]])      # top, CCW from above
            out.append([[*a, z0], [*c, z0], [*b, z0]])      # bottom, reversed
        for r in rings:                                     # exterior CCW, holes CW (orient)
            m = len(r)
            for i in range(m):
                p, q = r[i], r[(i + 1) % m]
                out.append([[*p, z0], [*q, z0], [*q, z1]])
                out.append([[*p, z0], [*q, z1], [*p, z1]])
    return np.array(out)


def edit(tris, rules, extra=()):
    """rules: list of (pred(z0, z1), fn(polygon) -> polygon). Returns the new triangle array."""
    zmin, zmax, flat, nz, ivs = slab_index(tris)
    keep = np.ones(len(tris), bool); new = []; touched = 0
    for z0, z1 in ivs:
        fns = [fn for pred, fn in rules if pred(z0, z1)]
        if not fns:
            continue
        side = (~flat) & (np.abs(zmin - z0) < 1e-3) & (np.abs(zmax - z1) < 1e-3)
        top = flat & (np.abs(zmax - z1) < 1e-3) & (nz > 0)
        bot = flat & (np.abs(zmin - z0) < 1e-3) & (nz < 0)
        g = slab_polygon(tris, top)
        g2 = slab_polygon(tris, bot)
        assert abs(g.area - g2.area) < 1e-2 * max(1, g.area), f"slab {z0}-{z1}: top/bottom caps disagree"
        for fn in fns:
            g = fn(g)
        keep &= ~(side | top | bot)
        if not g.is_empty:
            new.append(prism(g, z0, z1))
        touched += 1
    for g, z0, z1 in extra:
        new.append(prism(g, z0, z1))
    out = np.vstack([tris[keep]] + new)
    return out, touched


def signed_volume(t):
    return np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6


def circ(x, y, r):
    return Point(x, y).buffer(r, 64)


def g2(d):
    from shapely import affinity
    hull = read_stl(os.path.join(d, "hull.stl")); v0 = signed_volume(hull)
    hw, w = 16 / 2 + 0.3, 7                     # P.root_w/2 + P.notch_clr, P.wire_cut(1)
    slots = unary_union([affinity.rotate(box(60, -hw - w, 95, -hw), a, origin=(0, 0)) for a in (135, 315)])
    hull2, n = edit(hull, [(lambda a, b: a >= 63 - 8 - 1e-3, lambda g: g.difference(slots))])
    print(f"hull G2: {n} slabs rebuilt, volume {v0/1000:.2f} -> {signed_volume(hull2)/1000:.2f} cm3")
    write_stl(os.path.join(d, "hull.stl"), hull2)


def g3(d):
    from shapely import affinity
    hull = read_stl(os.path.join(d, "hull.stl")); v0 = signed_volume(hull)
    mirror = lambda g: g.union(affinity.scale(g, -1, 1, origin=(0, 0))).buffer(0)
    pis = [(x, y) for x in (24.5, -24.5) for y in (51.5, 109.5)]
    pil = unary_union([circ(x, y, 2.6 / 2) for x, y in pis])
    lead = unary_union([circ(x, y, 3.2 / 2) for x, y in pis])
    sma = box(17 - 6.5, -102 - 2.5, 17 + 6.5, -102 + 2.5)
    rules = [
        (lambda a, b: a >= 55 - 1e-3, mirror),
        (lambda a, b: a >= 3 - 1e-3 and b <= 9 + 1e-3, lambda g: g.difference(pil)),
        (lambda a, b: a >= 8 - 1e-3 and b <= 9 + 1e-3, lambda g: g.difference(lead)),
        (lambda a, b: a >= 28.5 - 1e-3 and b <= 41.5 + 1e-3, lambda g: g.difference(sma)),
    ]
    hull2, n = edit(hull, rules)
    print(f"hull G3: {n} slabs rebuilt, volume {v0/1000:.2f} -> {signed_volume(hull2)/1000:.2f} cm3")
    write_stl(os.path.join(d, "hull.stl"), hull2)


if __name__ == "__main__":
    d = sys.argv[1]
    if sys.argv[2:] == ["g2"]:
        g2(d); sys.exit()
    if sys.argv[2:] == ["g3"]:
        g3(d); sys.exit()
    pegs = [(0, 130), (0, -95)]
    # ---- hull (z = 0 floor bottom; floor top 3; arm floor 43; deck seat 63)
    hull = read_stl(os.path.join(d, "hull.stl"))
    v0 = signed_volume(hull)
    posts = unary_union([circ(23, 0, 3.8), circ(-23, 0, 3.8)])
    slots = box(-200, -11, -32, 11).union(box(32, -11, 200, 11))
    pegh = unary_union([circ(x, y, 4.3 / 2) for x, y in pegs])
    rules = [
        (lambda a, b: a >= 3 - 1e-3 and b <= 30 + 1e-3, lambda g: g.difference(posts)),
        (lambda a, b: a >= 34 - 1e-3 and b <= 37.5 + 1e-3, lambda g: g.difference(slots)),
        (lambda a, b: a >= 55 - 1e-3, lambda g: g.difference(pegh)),
    ]
    hull2, n = edit(hull, rules)
    print(f"hull: {n} slabs rebuilt, volume {v0/1000:.1f} -> {signed_volume(hull2)/1000:.1f} cm3")
    write_stl(os.path.join(d, "hull.stl"), hull2)
    # ---- deck (z = 0 underside, plate 0..3, hanging parts below 0)
    deck = read_stl(os.path.join(d, "deck.stl"))
    v0 = signed_volume(deck)
    fill = unary_union([circ(x, y, 2.0) for x, y in pegs])
    rules = [(lambda a, b: a >= -1e-3 and b <= 3 + 1e-3, lambda g: g.union(fill))]
    extra = [(circ(x, y, 2.0), -6.0, 0.0) for x, y in pegs]
    deck2, n = edit(deck, rules, extra)
    print(f"deck: {n} slabs rebuilt + {len(extra)} pegs, volume {v0/1000:.1f} -> {signed_volume(deck2)/1000:.1f} cm3")
    write_stl(os.path.join(d, "deck.stl"), deck2)
