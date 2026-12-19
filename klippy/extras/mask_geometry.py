# MaskMesh pure-geometry core.
# Copyright (c) 2026 Clifford Galli. MIT License; see MASKMESH_LICENSE.
#
# Decides WHICH lattice cells get probed during adaptive bed meshing and HOW
# the surviving probe results are re-expanded into a full rectangular mesh.
# Importable without klippy; the klippy extra (mask_mesh.py) re-exports it.
#
# Coordinates: polygons are closed rings of (x, y) tuples (last point != first).
# Grids: grid_xs / grid_ys are the sorted unique lattice coordinates;
# membership rows follow grid_ys order, columns follow grid_xs order
# (matching stock bed_mesh row-major base_points).

import bisect
import math


def derive_margin(grid_xs, grid_ys, factor=0.5, cap=25.0):
    """margin = min(factor * d, cap), d = the larger adapted probe
    spacing. A fixed mm margin is a fixed fraction of ONE CELL whose
    size changes with every print (the adaptive lattice is
    bbox-derived), so edge capture becomes luck of sub-cell placement
    (real slice proof: a cone's 8 ring points sat 4.1 mm outside the
    rim edge — missed by a 2 mm margin, captured by 5 mm). With
    factor*d every part edge is guaranteed a probe within factor*d of
    it, and the mask becomes placement- and scale-invariant. Cost is a
    perimeter tax (~perimeter/d ring cells), bounded by cap.
    Callers may pass unsorted coordinates (sorted defensively)."""
    spacings = []
    for coords in (grid_xs, grid_ys):
        n = len(coords)
        if n >= 2:
            span = max(coords) - min(coords)
            spacings.append(span / (n - 1))
    d = max(spacings) if spacings else 0.0
    return min(factor * d, cap)


def polygons_outside_lattice(grid_xs, grid_ys, polygons, margin=0.0):
    """True iff NO polygon can touch the lattice box expanded by margin.
    Exact for single rings: a polygon touching the box necessarily has a
    bounding box that intersects it (so no false rejections). Callers
    must treat True as a loud mask-disable, not a silent zero-mask.
    Callers may pass unsorted coordinates (sorted defensively)."""
    if not polygons or not grid_xs or not grid_ys:
        return False
    lo_x, hi_x = min(grid_xs) - margin, max(grid_xs) + margin
    lo_y, hi_y = min(grid_ys) - margin, max(grid_ys) + margin
    for poly in polygons:
        if not poly:
            continue  # empty ring contributes nothing
        pxs = [p[0] for p in poly]
        pys = [p[1] for p in poly]
        if min(pxs) <= hi_x and max(pxs) >= lo_x \
                and min(pys) <= hi_y and max(pys) >= lo_y:
            return False
    return True


def point_in_polygon(x, y, poly, holes=()):
    """Ray-cast crossing-number point-in-polygon with hole support.

    Boundary semantics: a point exactly ON any edge (outer or hole) counts
    as INSIDE. This is an implementation detail made moot in practice by the
    dilation margin. Implemented as an explicit on-edge test followed by the
    parity cast, so winding order is irrelevant.
    """
    for ring in (poly, *holes):
        if _on_edge(x, y, ring):
            return True
    if _crossings(x, y, poly) % 2 == 0:
        return False
    for ring in holes:
        if _crossings(x, y, ring) % 2:
            return False
    return True


def _on_edge(x, y, ring, eps=1e-9):
    n = len(ring)
    for i in range(n):
        ax, ay = ring[i]
        bx, by = ring[(i + 1) % n]
        if _seg_dist(x, y, ax, ay, bx, by) <= eps:
            return True
    return False


def _crossings(x, y, ring):
    n = 0
    px, py = ring[-1]
    for qx, qy in ring:
        if (py > y) != (qy > y):
            # x coord of the edge at scanline y (edge strictly crosses)
            xint = px + (y - py) * (qx - px) / (qy - py)
            if x < xint:
                n += 1
        px, py = qx, qy
    return n


def _seg_dist(x, y, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    if dx == 0.0 and dy == 0.0:
        return math.hypot(x - ax, y - ay)
    t = ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    return math.hypot(x - (ax + t * dx), y - (ay + t * dy))


def dist_to_polygons(x, y, polygons):
    """Distance from (x, y) to the nearest edge of any polygon; 0.0 if
    inside or on any polygon."""
    best = math.inf
    inside = False
    for poly in polygons:
        if point_in_polygon(x, y, poly):
            return 0.0
        n = len(poly)
        for i in range(n):
            ax, ay = poly[i]
            bx, by = poly[(i + 1) % n]
            d = _seg_dist(x, y, ax, ay, bx, by)
            if d < best:
                best = d
    return best


def build_membership(grid_xs, grid_ys, polygons, margin=0.0, tick=None):
    """Boolean lattice: cell kept = inside ANY polygon OR within `margin`
    of any polygon edge (inclusive of the boundary).

    tick: optional zero-arg callback, invoked once per lattice cell. The
    CALLER owns pacing (first_layer.pacer wraps a reactor yield): this
    function runs synchronously inside start_probe while a print moves.
    """
    if not polygons:
        return [[False] * len(grid_xs) for _ in grid_ys]
    rows = []
    for y in grid_ys:
        row = []
        for x in grid_xs:
            if tick is not None:
                tick()
            kept = any(point_in_polygon(x, y, poly) for poly in polygons)
            if not kept and margin > 0.0:
                kept = dist_to_polygons(x, y, polygons) <= margin + 1e-9
            row.append(kept)
        rows.append(row)
    return rows


def ensure_min_coverage(membership, grid_xs, grid_ys, polygons, margin=0.0,
                        tick=None):
    """Floor: every object must keep at least one lattice cell. An
    object entirely between lattice points (small part, coarse adapted
    lattice) would otherwise probe nothing under it. Coverage is checked
    PER OBJECT (union coverage by a neighbour doesn't count). Returns
    the list of forced (row, col) cells; membership is updated in
    place. `tick` (optional) is invoked once per cell; the caller owns
    pacing."""
    forced = []
    for poly in polygons:
        covered = False
        best = None
        for r, y in enumerate(grid_ys):
            for c, x in enumerate(grid_xs):
                if tick is not None:
                    tick()
                if point_in_polygon(x, y, poly):
                    covered = True
                    break
                if margin > 0.0 and \
                        dist_to_polygons(x, y, [poly]) <= margin + 1e-9:
                    covered = True
                    break
                d = dist_to_polygons(x, y, [poly])
                if best is None or d < best[0] - 1e-9:
                    best = (d, r, c)
            if covered:
                break
        if not covered:
            assert best is not None
            d, r, c = best
            membership[r][c] = True
            forced.append((r, c))
    return forced


def build_membership_multi(grid_xs, grid_ys, objects, margin=0.0):
    """Same, over a list of (polygon, holes) object rings. Evaluated
    per-object and unioned: a hole inside one object may be filled by
    another object's polygon. Dilation uses the outer rings' edges."""
    if not objects:
        return [[False] * len(grid_xs) for _ in grid_ys]
    rows = []
    for y in grid_ys:
        row = []
        for x in grid_xs:
            kept = False
            for poly, holes in objects:
                if point_in_polygon(x, y, poly, holes):
                    kept = True
                    break
                if (margin > 0.0
                        and dist_to_polygons(x, y, [poly]) <= margin + 1e-9):
                    kept = True
                    break
            row.append(kept)
        rows.append(row)
    return rows


def _row_runs(membership):
    """Maximal kept-cell runs: list of (row, col_start, col_end) inclusive."""
    runs = []
    for r, row in enumerate(membership):
        c = 0
        while c < len(row):
            if row[c]:
                c0 = c
                while c < len(row) and row[c]:
                    c += 1
                runs.append((r, c0, c - 1))
            else:
                c += 1
    return runs


def plan_probe_path(membership):
    """Order kept cells as run-contiguous travel: each row-run is walked in
    one direction exactly once; runs are visited nearest-neighbor to the
    previous run's exit point, entering from the nearer end. Returns a list
    of (row, col) in path order."""
    runs = _row_runs(membership)
    if not runs:
        return []
    # start at the first kept cell in row-major (stock) order
    start_row = next(r for (r, c0, c1) in runs)
    runs.sort(key=lambda rc: (rc[0] != start_row, rc))
    remaining = list(runs)
    first = remaining.pop(0)
    r, c0, c1 = first
    path = [(r, c) for c in range(c0, c1 + 1)]
    cur = (r, c1)
    while remaining:
        # nearest end of each remaining run to current position
        best = None
        for run in remaining:
            rr, rc0, rc1 = run
            for entry, exit_ in (((rr, rc0), (rr, rc1)),
                                 ((rr, rc1), (rr, rc0))):
                d = math.dist(cur, entry)
                if best is None or d < best[0]:
                    best = (d, run, entry, exit_)
        _, run, entry, exit_ = best
        remaining.remove(run)
        rr, ca, cb = run
        cols = (range(ca, cb + 1) if entry[1] == ca
                else range(cb, ca - 1, -1))
        path.extend((rr, c) for c in cols)
        cur = exit_
    return path


def nearest_index(values, v):
    """Index of the sorted lattice value nearest v.

    Stock bed_mesh computes the same column twice, as min_x + j*dist and
    max_x - j*dist, which differ by ~1e-13 (serpentine float noise).
    Rounding can't collapse that: a value sitting on a rounding half
    (adaptive bounds like 2.30565 put every column there) rounds to
    different keys from each side. Snapping to the nearest lattice value
    always lands on one cell, since real spacing is >= 1mm."""
    i = bisect.bisect_left(values, v)
    if i == len(values) or (i and v - values[i - 1] <= values[i] - v):
        return i - 1
    return i


def lattice_rc(xs, ys, x, y):
    """(row, col) of the lattice cell at (x, y)."""
    return (nearest_index(ys, y), nearest_index(xs, x))


def build_fill_plan(base_points, membership, path, grid_xs, grid_ys):
    """Pre-compute, for every masked cell, the anchors used to extrapolate
    its z at finalize time.

    Anchor precedence (documented load-bearing rule):
      1. same-row nearest kept cells left and right;
      2. same-column nearest kept cells above and below (mirrors rule 1
         for a fully-masked row);
      3. 2-D IDW over the 4 nearest kept cells (corner/one-sided cases).

    Anchor SPANS are not bounded: rule 1/2 take the nearest kept cell
    per side whatever the distance, and a diagonal layout can leave a
    masked cell with 1..4 one-sided IDW anchors. Every masked z is
    still a convex combination of real probes (no overshoot), but
    accuracy degrades with span — see README 'Fill quality'.

    The returned plan is keyed by lattice (row, col), and expand_positions
    snaps each base point to its cell, because stock bed_mesh walks the
    lattice SERPENTINE, which does NOT match (row, col) list order:
      {'path': [(x, y), ...] in path order,
       'path_rc': [(row, col), ...] in path order,
       'fill': {(row, col): [anchor (row, col), ...]},
       'xs': grid_xs, 'ys': grid_ys}"""
    nrows = len(membership)
    ncols = len(membership[0]) if nrows else 0
    fill = {}
    for r in range(nrows):
        for c in range(ncols):
            if membership[r][c]:
                continue
            left = next((cc for cc in range(c - 1, -1, -1)
                         if membership[r][cc]), None)
            right = next((cc for cc in range(c + 1, ncols)
                          if membership[r][cc]), None)
            if left is not None and right is not None:
                fill[(r, c)] = [(r, left), (r, right)]
                continue
            above = next((rr for rr in range(r - 1, -1, -1)
                          if membership[rr][c]), None)
            below = next((rr for rr in range(r + 1, nrows)
                          if membership[rr][c]), None)
            if above is not None and below is not None:
                fill[(r, c)] = [(above, c), (below, c)]
                continue
            # 2-D IDW over the 4 nearest kept cells
            kept = [(rr, cc) for rr in range(nrows)
                    for cc in range(ncols) if membership[rr][cc]]
            d0, d1 = grid_xs[c], grid_ys[r]
            kept.sort(key=lambda rc: (d0 - grid_xs[rc[1]]) ** 2
                                  + (d1 - grid_ys[rc[0]]) ** 2)
            fill[(r, c)] = kept[:4]
    return {'path': [(grid_xs[c], grid_ys[r]) for r, c in path],
            'path_rc': list(path), 'fill': fill,
            'xs': grid_xs, 'ys': grid_ys}


def expand_positions(base_points, plan, positions):
    """Expand probed results back to full-grid length, emitting one entry
    per base_point IN THE ORDER GIVEN — whatever order stock uses
    (serpentine included), which is what lets bed_mesh.probe_finalize
    run unmodified on its zip/length/isclose checks.

    positions: probed z values in `plan['path']` order (len == kept
    count). Kept cells re-emit their z at the base point's own (x, y), so
    stock's isclose(0.5) coord check passes exactly; masked cells carry
    the inverse-distance-weighted mean of their plan anchors."""
    xs, ys = plan['xs'], plan['ys']
    zmap = dict(zip(plan['path_rc'], positions))
    fill = plan['fill']
    out = []
    for p in base_points:
        xy = (p[0], p[1])
        key = lattice_rc(xs, ys, *xy)
        if key in zmap:
            out.append([xy[0], xy[1], zmap[key]])
            continue
        num = den = 0.0
        anchors = fill[key]
        if not anchors:
            # fail-loud at the API boundary: an anchorless masked cell
            # is a build_fill_plan contract violation, never a silent
            # constant-z extrapolation
            raise ValueError(
                "mask_geometry: masked cell (%.3f, %.3f) has no fill"
                " anchors" % xy)
        for a in anchors:
            d = math.hypot(xy[0] - xs[a[1]], xy[1] - ys[a[0]])
            w = 1e9 if d <= 1e-9 else 1.0 / d
            num += w * zmap[a]
            den += w
        out.append([xy[0], xy[1], num / den])
    return out
