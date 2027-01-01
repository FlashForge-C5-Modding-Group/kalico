# MaskMesh first-layer derivation core (Phase 0).
# Copyright (c) 2026 Clifford Galli. MIT License; see MASKMESH_LICENSE.
#
# Extracts the bed-CONTACT footprint from a sliced gcode file's layer 1,
# as opposed to the slicer's MAX-XY-PROJECTION polygons
# (klippy/extras exclude_object). Importable without klippy; shared by
# scripts/corpus_report.py (offline gate) and, on gate PASS, the klippy
# extra — one parser, no dual path.
#
# Spike recipe provenance (references/first-layer-derivation.md), with
# the review-round corrections of 2026-12-04:
#   * Layer-1 boundary: the first marker AFTER layer-1 extrusion began.
#     Extrusion BEFORE the first marker is start gcode (purge/prime) —
#     never layer 1; every slicer family that emits markers puts one at
#     the start of layer 1. Markers recognized: ;LAYER_CHANGE (Orca/
#     Prusa family) and ;LAYER: (Cura family, 0-based — layer 0 IS the
#     first layer; the boundary rule is index-agnostic).
#   * Extrusion = E increase (absolute) / E > 0 per move (relative M83).
#     Axes omitted from a move HOLD their previous position (legal and
#     common), and E-only moves (retract/unretract/prime, no XY) update
#     the tracked E without contributing a segment.
#   * Extrusion after layer 1's opener but before the first
#     EXCLUDE_OBJECT_DEFINE is purge/prime, never object contact: filtered.
#   * Arcs exist even in simple parts' layer 1: linearized from I/J
#     center params (an omitted I or J defaults to 0, matching firmware
#     semantics); they bound the footprint — chord-treating is banned.
#     R-without-I/J and closed full circles (incl. the no-XY 'P' form)
#     RAISE instead of guessing.
#   * G90/G91 XY move modes and G92 X/Y position resets are tracked.
#   * Parsing stops at the end of layer 1. A brim-heavy layer can still
#     be tens of thousands of lines (~0.1 s parse on a Pi-class host);
#     the parser yields through the pacer so a live print's move queue
#     does not starve.
#
# `stats` (optional dict) receives `starts`: the EXCLUDE_OBJECT_START
# names seen inside the captured layer-1 window. The klippy caller
# compares that count with the defined objects to detect sequential
# ("by object") prints, where one contiguous layer-1 region covers only
# the first-printed object.
#
# Cell convention matches mask_geometry: row -> grid_ys, col -> grid_xs;
# a point maps to the nearest lattice point (Voronoi partition of the
# bed). Points outside the lattice CLAMP onto the edge — a contact patch
# beyond the mesh range must never be silently dropped.

import bisect
import math
import time

LAYER_MARKERS = (";LAYER_CHANGE", ";LAYER:")   # Orca/Prusa, Cura families
FIRST_LAYER_END_EPS = 1e-9
ARC_STEP = math.radians(15.0)   # <=15 deg chords: circle-bound safe
TICK_WORK = 4000                # FALLBACK ceiling (lines/segs between
                                # ticks) for frozen/simulated clocks —
                                # see _pacer; no longer the primary law
TICK_CHECK = 32                 # lines/segs between yield-budget checks
TICK_BUDGET = 0.015             # max wall time between yields, seconds
_clock = time.monotonic         # yield clock; tests monkeypatch this


class FirstLayerError(Exception):
    """Layer-1 geometry could not be established (fail loud, fall back)."""


try:
    from . import mask_geometry as mg
except ImportError:      # standalone import (tests, scripts/, no klippy pkg)
    import mask_geometry as mg


def _pacer(tick):
    """Wrap a zero-arg tick so yields are budgeted by WALL TIME.

    The Trident incident (2026-12-07): a count (TICK_WORK) makes the
    yield interval 'whatever N units take on the machine that happened
    to be calibrated' — ~35 ms chunks on the Pi 5 became ~180 ms on the
    printer host, and the MCU's lookahead drained between two yields
    ('Timer too close'). The invariant is TIME, not work: the loop
    calls step() every TICK_CHECK units; step yields once ~15 ms of
    wall time have elapsed since the last yield. Heavy files take MORE
    chunks, never bigger ones — host-invariant by construction.
    TICK_WORK remains the count ceiling for frozen/simulated clocks
    (offline rigs stub monotonic constant), so chunking never depends
    on a working clock. tick() exceptions propagate unchanged (the
    klippy caller's polygon-source fallback owns that policy)."""
    if tick is None:
        return None

    state = [0, _clock()]          # units since last yield, ref time

    def step():
        state[0] += TICK_CHECK
        if _clock() - state[1] < TICK_BUDGET and state[0] < TICK_WORK:
            return
        state[0] = 0
        state[1] = _clock()
        tick()
    return step


def _fields(tokens):
    """Map gcode letter fields to floats; non-numeric tails tolerated."""
    out = {}
    for tok in tokens[1:]:
        if not tok or tok[0] not in "XYZIJEFRST":
            continue
        try:
            out[tok[0]] = float(tok[1:])
        except ValueError:
            continue
    return out


def parse_first_layer(path, tick=None, stats=None, collect_segments=True,
                      lenient_arcs=False):
    """Extruding XY segments of layer 1 as (x0, y0, x1, y1) tuples.

    tick: optional zero-arg callback, invoked by time-budgeted pacing
    (motion-safety chunking — _pacer; the klippy caller yields to the
    reactor between chunks).

    stats: optional dict; receives `starts` = the set of
    EXCLUDE_OBJECT_START names seen in the captured layer-1 window
    (used by the klippy caller to detect by-object/sequential prints,
    where this one contiguous region covers only the first object),
    `bbox` = (min_x, min_y, max_x, max_y) of all layer-1 extrusion
    (brims, skirts and supports too; None without any),
    `start` = (x, y, z) where the first of it begins (or None), and
    `prime_tower_bbox` = the same of the prime tower and its brim
    (None when the file has no prime tower).

    Raises FirstLayerError on unreadable files, files with no layer
    marker at all, and arcs whose geometry is ambiguous (R-without-IJ,
    closed circles in any endpoint form).
    """
    try:
        f = open(path, "r", errors="ignore")
    except OSError as exc:
        raise FirstLayerError(f"cannot read gcode file: {exc}")
    segs = []
    pre = []                 # post-marker, pre-define extrusion (purge?)
    starts = set()           # EXCLUDE_OBJECT_START names in layer 1
    x = y = None
    e_abs = 0.0
    rel_e = False
    rel_xy = False           # G91: X/Y fields are deltas
    marker_seen = False
    started = False          # layer-1 extrusion has begun
    define_seen = False      # first EXCLUDE_OBJECT_DEFINE gates purge
    in_prime_type = False    # current ;TYPE is Prime tower
    in_brim = False          # inside WIPE_TOWER_BRIM block
    in_wipe = False          # inside toolchange WIPE_TOWER block
    tower_bbox = None        # layer-1 prime tower extrusion bounds
    bbox = None              # all layer-1 extrusion bounds
    start = None             # where the first of it begins
    z = 0.0
    n_lines = 0
    tick = _pacer(tick)
    try:
        with f:
            for line in f:
                n_lines += 1
                if tick is not None and n_lines % TICK_CHECK == 0:
                    tick()
                s = line.strip()
                if not s:
                    continue
                if any(s.startswith(m) for m in LAYER_MARKERS):
                    # Layer 1 ENDS at the first marker that arrives after
                    # layer-1 extrusion began — and also at the SECOND
                    # marker when layer 1 has no extrusion at all (a
                    # silently skipped layer must not hand layer 2's
                    # plastic to the caller as layer 1). The file's FIRST
                    # marker opens layer 1 (it can never end it);
                    # extrusion seen before it belongs to start gcode and
                    # is discarded.
                    if started or marker_seen:
                        return _finish(segs, pre, define_seen, stats,
                                       starts, tower_bbox, bbox, start)
                    marker_seen = True
                    in_prime_type = False
                    in_brim = False
                    in_wipe = False
                    continue
                if s.startswith("EXCLUDE_OBJECT_START"):
                    if marker_seen:
                        for tok in s.split()[1:]:
                            if tok.upper().startswith("NAME="):
                                starts.add(tok.split("=", 1)[1])
                    continue
                if s.startswith("EXCLUDE_OBJECT_DEFINE"):
                    if not define_seen:
                        define_seen = True
                        pre.clear()          # purge after marker: dropped
                        bbox = start = None
                    continue
                if s[0] in ";#":
                    if marker_seen:
                        body = s.upper().lstrip(";# ")
                        if body.startswith("TYPE:"):
                            in_prime_type = (
                                body[5:].strip() == "PRIME TOWER")
                        elif body.startswith("WIPE_TOWER_BRIM_START"):
                            in_brim = True
                        elif body.startswith("WIPE_TOWER_BRIM_END"):
                            in_brim = False
                        elif body.startswith("WIPE_TOWER_START"):
                            in_wipe = True
                        elif body.startswith("WIPE_TOWER_END"):
                            in_wipe = False
                    continue
                parts = s.split()
                cmd = parts[0]
                if cmd == "M83":
                    rel_e = True
                    continue
                if cmd == "M82":
                    rel_e = False
                    continue
                if cmd == "G90":
                    rel_xy = False
                    continue
                if cmd == "G91":
                    rel_xy = True
                    continue
                if cmd == "G92":
                    gf = _fields(parts)
                    if "X" in gf:
                        x = gf["X"]
                    if "Y" in gf:
                        y = gf["Y"]
                    if "E" in gf:
                        e_abs = gf["E"]
                    continue
                if cmd not in ("G0", "G1", "G2", "G3"):
                    continue
                fl = _fields(parts)
                if "Z" in fl:
                    z = z + fl["Z"] if rel_xy else fl["Z"]
                # Omitted axes HOLD position (G91: zero delta).
                px = fl.get("X")
                py = fl.get("Y")
                nx = (x if x is not None else 0.0) + px if rel_xy \
                    and px is not None else (px if px is not None else x)
                ny = (y if y is not None else 0.0) + py if rel_xy \
                    and py is not None else (py if py is not None else y)
                arc = cmd in ("G2", "G3")
                tower_active = (marker_seen and not in_wipe
                                and (in_prime_type or in_brim))
                if arc:
                    if not marker_seen:
                        # Start-gcode arc (e.g. a nozzle wipe): position
                        # and E tracking continue, but it is not layer-1
                        # geometry — ambiguity must not abort a file
                        # whose layer 1 is perfectly parseable. An
                        # endpoint we cannot resolve just leaves position
                        # as-is (same as a skipped move in any parser).
                        if nx is not None and ny is not None:
                            x, y = nx, ny
                        elif "X" in fl or "Y" in fl:
                            raise FirstLayerError(
                                "start-gcode arc without prior XY")
                        if "E" in fl and not rel_e:
                            e_abs = fl["E"]
                        continue
                    if nx is None or ny is None:
                        raise FirstLayerError(
                            "arc without endpoint position")
                    extruding = _arc_extrudes(fl, rel_e, e_abs)
                    try:
                        arc_segs = _arc_segments(cmd, x, y, nx, ny, fl)
                    except FirstLayerError:
                        if not lenient_arcs:
                            raise
                        arc_segs = (
                            [(x, y, nx, ny)]
                            if x is not None and y is not None
                            and (nx != x or ny != y) else [])
                    if extruding and marker_seen:
                        started = True
                        if collect_segments:
                            (segs if define_seen else pre).extend(arc_segs)
                        if start is None and arc_segs:
                            start = arc_segs[0][:2] + (z,)
                        for seg in arc_segs:
                            bbox = _bbox_add(bbox, seg)
                            if tower_active:
                                tower_bbox = _bbox_add(tower_bbox, seg)
                    if "E" in fl and not rel_e:
                        e_abs = fl["E"]
                    x, y = nx, ny
                    continue
                if rel_e:
                    extruding = fl.get("E", 0.0) > 0.0
                else:
                    ne = fl.get("E", e_abs)
                    extruding = ne > e_abs + FIRST_LAYER_END_EPS
                    e_abs = ne      # E-only moves keep absolute E current
                if extruding and marker_seen and nx is not None \
                        and ny is not None and x is not None and y is not \
                        None and (nx != x or ny != y):
                    started = True
                    if collect_segments:
                        (segs if define_seen else pre).append(
                            (x, y, nx, ny))
                    bbox = _bbox_add(bbox, (x, y, nx, ny))
                    if start is None:
                        start = (x, y, z)
                    if tower_active:
                        tower_bbox = _bbox_add(tower_bbox,
                                               (x, y, nx, ny))
                x, y = nx, ny
    except OSError as exc:
        raise FirstLayerError(f"gcode read failed mid-file: {exc}")
    if not marker_seen:
        raise FirstLayerError(
            "no layer marker found — cannot establish layer-1 boundary")
    return _finish(segs, pre, define_seen, stats, starts, tower_bbox, bbox,
                   start)


def _bbox_add(bbox, seg):
    x0, y0, x1, y1 = seg
    if bbox is None:
        return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
    return (min(bbox[0], x0, x1), min(bbox[1], y0, y1),
            max(bbox[2], x0, x1), max(bbox[3], y0, y1))


def parse_areas(path, tick=None):
    """(area, start, tower) of layer 1: the bounds of everything it
    prints, as (min_x, min_y, max_x, max_y), the (x, y, z) where that
    begins, and the bounding-box polygon of its prime tower/brim. Each
    is None when there is none.

    For the tower, extrusions under ;TYPE:Prime tower and
    WIPE_TOWER_BRIM count; toolchange wipe moves between
    WIPE_TOWER_START/END do not (they are nozzle-purge lines outside
    the tower footprint).
    """
    stats = {}
    parse_first_layer(path, tick=tick, stats=stats,
                      collect_segments=False, lenient_arcs=True)
    area, start = stats["bbox"], stats["start"]
    tower = stats["prime_tower_bbox"]
    if tower is None:
        return area, start, None
    min_x, min_y, max_x, max_y = tower
    if (max_x - min_x <= FIRST_LAYER_END_EPS
            or max_y - min_y <= FIRST_LAYER_END_EPS):
        return area, start, None
    return area, start, [[min_x, min_y], [max_x, min_y],
                         [max_x, max_y], [min_x, max_y]]


def _finish(segs, pre, define_seen, stats=None, starts=None,
            tower_bbox=None, bbox=None, start=None):
    """A file that never emits EXCLUDE_OBJECT_DEFINE has no purge
    boundary to draw — its whole layer-1 extrusion stands as contact
    candidates (nothing to filter against)."""
    if stats is not None:
        stats["starts"] = frozenset(starts or ())
        stats["prime_tower_bbox"] = tower_bbox
        stats["bbox"] = bbox
        stats["start"] = start
    return segs if define_seen else pre


def _arc_extrudes(fl, rel_e, e_abs):
    """G-code law: E is not modal — a move without E does not extrude.
    A silent G2/G3 is a travel arc (no plastic), so it contributes no
    contact; only an explicit E increase (absolute) or E > 0 (relative
    M83) is extruding."""
    if "E" not in fl:
        return False
    if rel_e:
        return fl["E"] > 0.0
    return fl["E"] > e_abs + FIRST_LAYER_END_EPS


def _arc_segments(cmd, x, y, nx, ny, fl):
    """Linearize G2/G3 from I/J center offsets into <=15-deg chords.

    An omitted I or J defaults to 0 (firmware semantics). Raises
    FirstLayerError for R-without-I/J (four arcs fit — guessing is
    banned) and closed full circles (endpoint == start in any form,
    incl. the no-XY 'P' form whose endpoint defaulted; center
    ambiguous, warrants a look).
    """
    if x is None or y is None:
        raise FirstLayerError("arc before first XY position")
    if "I" not in fl and "J" not in fl:
        raise FirstLayerError(
            "arc without I/J center params (R-form is ambiguous)")
    cx, cy = x + fl.get("I", 0.0), y + fl.get("J", 0.0)
    r = math.hypot(x - cx, y - cy)
    if r <= FIRST_LAYER_END_EPS:
        raise FirstLayerError("arc with degenerate radius")
    if abs(nx - x) <= FIRST_LAYER_END_EPS and abs(ny - y) <= FIRST_LAYER_END_EPS:
        raise FirstLayerError("closed full-circle arc in layer 1")
    a0 = math.atan2(y - cy, x - cx)
    a1 = math.atan2(ny - cy, nx - cx)
    cw = cmd == "G2"                     # G2 clockwise, G3 counter-cw
    sweep = (a0 - a1) % (2.0 * math.pi) if cw \
        else (a1 - a0) % (2.0 * math.pi)
    n = max(2, math.ceil(sweep / ARC_STEP))
    sign = -1.0 if cw else 1.0
    pts = [(cx + r * math.cos(a0 + sign * sweep * k / n),
            cy + r * math.sin(a0 + sign * sweep * k / n))
           for k in range(n + 1)]
    pts[0] = (x, y)                      # pin endpoints exactly
    pts[-1] = (nx, ny)
    return [(pts[k][0], pts[k][1], pts[k + 1][0], pts[k + 1][1])
            for k in range(n)]


def _require_ascending(coords, what):
    """Lattice order IS the mask's indexing contract (mask_geometry row/
    col convention). rasterize sorts internally but derived_masks indexes
    the caller's lists, so a shuffled/descending lattice would silently
    mark the wrong columns — a loud reject is the only safe answer."""
    coords = list(coords)
    if any(b <= a for a, b in zip(coords, coords[1:])):
        raise FirstLayerError(
            "%s lattice must be strictly ascending" % what)
    return coords


def rasterize(segments, grid_xs, grid_ys, tick=None):
    """Lattice cells whose Voronoi territory a segment touches, as a set
    of (row, col).

    Exact, not sampled: a segment clipping a cell's territory with an
    arbitrarily short chord still marks it (point-sampling cannot
    guarantee coverage). Each cell's Voronoi rectangle spans the
    midpoints to its neighbours; edge cells own everything beyond,
    matching the clamp policy. Rows follow grid_ys, cols follow grid_xs
    (mask_geometry convention)."""
    xs = _require_ascending(grid_xs, "x")
    ys = _require_ascending(grid_ys, "y")
    if not xs or not ys:
        raise FirstLayerError("empty lattice")

    def bounds(coords, i):
        lo = -math.inf if i == 0 else (coords[i - 1] + coords[i]) / 2.0
        hi = (math.inf if i == len(coords) - 1
              else (coords[i] + coords[i + 1]) / 2.0)
        return lo, hi

    xbounds = [bounds(xs, i) for i in range(len(xs))]
    ybounds = [bounds(ys, i) for i in range(len(ys))]
    cells = set()
    tick = _pacer(tick)
    for k, (x0, y0, x1, y1) in enumerate(segments):
        if tick is not None and k % TICK_CHECK == 0:
            tick()
        bx0, bx1 = min(x0, x1), max(x0, x1)
        by0, by1 = min(y0, y1), max(y0, y1)
        c0 = max(_nearest(xs, bx0) - 1, 0)
        c1 = min(_nearest(xs, bx1) + 1, len(xs) - 1)
        r0 = max(_nearest(ys, by0) - 1, 0)
        r1 = min(_nearest(ys, by1) + 1, len(ys) - 1)
        for r in range(r0, r1 + 1):
            ry0, ry1 = ybounds[r]
            for c in range(c0, c1 + 1):
                rx0, rx1 = xbounds[c]
                if _seg_hits_rect(x0, y0, x1, y1, rx0, ry0, rx1, ry1):
                    cells.add((r, c))
    return cells


def _seg_hits_rect(x0, y0, x1, y1, rx0, ry0, rx1, ry1):
    """Liang-Barsky clip: True iff the segment shares any point with the
    (possibly unbounded) rectangle. Degenerate zero-length segments
    reduce to the point-in-rect test."""
    t0, t1 = 0.0, 1.0
    for p, q in ((x0 - x1, x0 - rx0), (x1 - x0, rx1 - x0),
                 (y0 - y1, y0 - ry0), (y1 - y0, ry1 - y0)):
        if p == 0.0:
            if q < 0.0:
                return False
        else:
            t = q / p
            if p < 0.0:
                if t > t0:
                    t0 = t
            else:
                if t < t1:
                    t1 = t
            if t0 > t1:
                return False
    return True


def _nearest(coords, v):
    lo, hi = 0, len(coords) - 1
    if hi < 0:
        raise FirstLayerError("empty lattice")
    while lo < hi:
        mid = (lo + hi) // 2
        if abs(coords[mid] - v) >= abs(coords[mid + 1] - v):
            lo = mid + 1
        else:
            hi = mid
    return lo


def islands(cells, conn=8):
    """Connected components of a cell set (conn=8 includes diagonals)."""
    remaining = set(cells)
    nbrs = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    if conn == 8:
        nbrs += [(-1, -1), (-1, 1), (1, -1), (1, 1)]
    out = []
    while remaining:
        seed = remaining.pop()
        comp = [seed]
        stack = [seed]
        while stack:
            r, c = stack.pop()
            for dr, dc in nbrs:
                nb = (r + dr, c + dc)
                if nb in remaining:
                    remaining.discard(nb)
                    comp.append(nb)
                    stack.append(nb)
        out.append(sorted(comp))
    return out


def island_bboxes(island_list, grid_xs, grid_ys):
    """(x0, y0, x1, y1) per island over its lattice POINTS; out-of-lattice
    indices clamp onto the edge, matching rasterize's clamp policy."""
    xs, ys = sorted(grid_xs), sorted(grid_ys)

    def clamp(i, n):
        return min(max(i, 0), n - 1)

    boxes = []
    for comp in island_list:
        cols = [xs[clamp(c, len(xs))] for _, c in comp]
        rows = [ys[clamp(r, len(ys))] for r, _ in comp]
        boxes.append((min(cols), min(rows), max(cols), max(rows)))
    return boxes


def derived_masks(gx, gy, segs, polys, margin, tick=None):
    """The shipped four-mode derivation (shared by the corpus
    instrument and the klippy extra — one truth table, no dual path).

    Footprint kept = raster cell OR any extrusion segment within margin
    of the lattice point (cells = exact territory at margin 0; margin is
    dilation, mirroring build_membership's polygon-margin semantics).
    Hybrid = footprint ∧ polygon — the menu ruling (2026-12-04): the AND
    runs on occupancy cells, island boxes are a diagnostic mode.

    Returns (footprint_mem, hybrid_mem, info) where mem grids follow
    build_membership's [row][col] shape and info carries: `bbox_mem`
    (island-box membership — a menu mode since 2026-12-04: kept iff any
    island box expanded by margin covers the point), islands, island
    bboxes, raster cell count, `outside` (contact cells with no
    projection coverage — the containment-guard evidence per Q1), and
    cond_* (min kept over traversed rows/cols: the fill-conditioning
    number for the ship gate)."""
    cells = rasterize(segs, gx, gy, tick=tick)
    isl = islands(cells)
    boxes = island_bboxes(isl, gx, gy)
    step = _pacer(tick)
    n_out = 0
    for r, c in cells:
        if step is not None:
            step()
        x, y = gx[c], gy[r]
        if (not any(mg.point_in_polygon(x, y, p) for p in polys)
                and mg.dist_to_polygons(x, y, polys) > margin):
            n_out += 1
    buckets = (_seg_buckets(segs, gx, gy, margin, tick=tick)
               if margin > 0.0 else {})
    footprint_mem = []
    for r, y in enumerate(gy):
        row = []
        for c, x in enumerate(gx):
            if step is not None:
                step()
            kept = (r, c) in cells
            if not kept and margin > 0.0:
                kept = any(mg._seg_dist(x, y, s[0], s[1], s[2], s[3])
                           <= margin
                           for s in buckets.get((r, c), ()))
            row.append(kept)
        footprint_mem.append(row)
    # one membership build per call: the klippy caller reuses it for the
    # containment evidence instead of rebuilding the same grid (69-190 ms
    # at 9x9-15x15 on a Pi 5, measured 2026-12-08)
    poly_mem = mg.build_membership(gx, gy, polys, margin, tick=step)
    hybrid_mem = [[footprint_mem[r][c] and poly_mem[r][c]
                    for c in range(len(gx))] for r in range(len(gy))]
    bbox_mem = []
    for y in gy:
        row = []
        for x in gx:
            if step is not None:
                step()
            row.append(any(b[0] - margin <= x <= b[2] + margin
                           and b[1] - margin <= y <= b[3] + margin
                           for b in boxes))
        bbox_mem.append(row)
    info = {"islands": len(isl), "boxes": boxes, "cells": len(cells),
            "outside": n_out, "bbox_mem": bbox_mem, "poly_mem": poly_mem,
            "cond_footprint": _conditioning(footprint_mem),
            "cond_hybrid": _conditioning(hybrid_mem),
            "cond_bbox": _conditioning(bbox_mem)}
    return footprint_mem, hybrid_mem, info


def _seg_buckets(segs, gx, gy, margin, tick=None):
    """(row, col) -> candidate segments whose margin-expanded bbox
    covers that lattice point. A segment no farther than `margin` from
    a point must overlap its bbox by `margin` on BOTH axes, so the
    bucket is a superset of the distance predicate: identical masks,
    cost O(segs * buckets-per-seg) instead of O(cells * segs). The
    dilation still runs the exact _seg_dist on each candidate."""
    gx = _require_ascending(gx, "x")
    gy = _require_ascending(gy, "y")
    buckets = {}
    tick = _pacer(tick)
    for k, seg in enumerate(segs):
        if tick is not None and k % TICK_CHECK == 0:
            tick()
        bx0 = min(seg[0], seg[2]) - margin
        bx1 = max(seg[0], seg[2]) + margin
        by0 = min(seg[1], seg[3]) - margin
        by1 = max(seg[1], seg[3]) + margin
        c0 = bisect.bisect_left(gx, bx0)
        c1 = bisect.bisect_right(gx, bx1)
        r0 = bisect.bisect_left(gy, by0)
        r1 = bisect.bisect_right(gy, by1)
        for r in range(r0, r1):
            row = buckets.setdefault(r, {})
            for c in range(c0, c1):
                row.setdefault(c, []).append(seg)
    flat = {(r, c): lst for r, row in buckets.items()
            for c, lst in row.items()}
    return flat


def _conditioning(mem):
    """Min kept count over TRAVERSED rows/cols (rows/cols with >=1 kept
    cell); 2-D kept sets with a 1 anywhere lean on 2-D IDW there."""
    rows = [sum(row) for row in mem if sum(row)]
    cols = [sum(col) for col in zip(*mem) if sum(col)]
    return min(rows + cols) if rows and cols else 0


# Public name for the klippy caller: mask_mesh wraps its reactor yield
# with this pacer before handing it to mask_geometry's per-cell loops.
pacer = _pacer
