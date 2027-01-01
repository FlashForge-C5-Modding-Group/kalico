# MaskMesh — shape-following adaptive bed mesh for Klipper.
# Copyright (c) 2026 Clifford Galli. MIT License; see MASKMESH_LICENSE.
# Vendored from https://github.com/SartorialGrunt0/maskmesh
#
# Macro layer (shipped cfg, rename_existing) captures EXCLUDE_OBJECT
# polygons and hands them to this extra; we then probe only the lattice
# cells covering the objects' real XY silhouette and re-expand the
# results so stock bed_mesh — ZMesh, profiles, moonraker visualization
# — sees an ordinary rectangular mesh. Zero edits to stock bed_mesh.py.
#
# Patched seams (all verified at klippy:connect, FAIL-LOUD):
#   bmc.update_config      — capture METHOD (read-only pass-through)
#   bmc.set_adaptive_mesh  — capture the adaptive verdict (pass-through)
#   bmc.generate_points    — the mask: re-issue kept points via the
#                            PUBLIC probe_helper.update_probe_points
#   bmc.probe_finalize     — expand kept z's back to base-lattice length
#                            so stock's zip/length/isclose checks run whole
#
# Policy: any seam surprise = config.error at startup. A silently-inert
# masking feature is the one unacceptable outcome (the KAMP lesson).

import inspect
import json
import logging
import math

try:
    from . import mask_geometry as mg
except ImportError:      # standalone import (unit tests run outside klippy)
    import mask_geometry as mg

try:
    from . import first_layer as fl
except ImportError:
    try:
        import first_layer as fl
    except ImportError:
        # A stale install (clone pulled, symlinks not re-created) must not
        # take Klipper down at startup: derived sources report the reason
        # and route through the fallback policy in _apply_mask.
        fl = None

KNOWN_GOOD = ("fe4eb865", "29d4ec2")

OBJECT_SOURCES = ("polygon", "footprint", "island-bbox", "hybrid")

# The polygon source probes the slicer's projection only, so a polygon
# fallback never measures brim/raft contact outside the objects. BOTH
# polygon-fallback routes — the parse-time _derivation_failure and the
# in-loop derived_masks handler — disclose this with the SAME clause, so a
# downgrade is never quiet about lost coverage (review-round-4 A-1).
_PROJECTION_CAVEAT = ("(projection only; brim/raft contact outside"
                      " the objects is not probed)")

# bed_mesh.ZrefMode is a plain int-constant class (bed_mesh.py:318);
# str(mode) is '2', NEVER '...PROBE' — compare numerically.
ZREF_MODE_PROBE = 2


class _ProbedPoint:
    """Shim shaped like the probing result objects bed_mesh's
    probe_finalize maps over (attributes bed_x/bed_y/bed_z)."""

    def __init__(self, x, y, z):
        self.bed_x = x
        self.bed_y = y
        self.bed_z = z


class _BedMeshView:
    """Adapts Kalico's BedMeshCalibrate to MaskMesh's probe-manager API."""

    def __init__(self, bmc):
        self._bmc = bmc
        self.probe_helper = bmc.probe_helper

    def get_base_points(self):
        return self._bmc.points

    @property
    def substitutes(self):
        return self._bmc.substituted_indices

    @property
    def is_round(self):
        return self._bmc.radius is not None

    def get_zero_ref_mode(self):
        return self._bmc.zero_reference_mode

    def get_zero_ref_pos(self):
        return self._bmc.zero_ref_pos


def _unique_sorted(coords, key):
    # dedupe serpentine float noise (~1e-13) by distance, keep raw values;
    # rounding can split a value sitting on a rounding half into two
    # columns. Real lattice spacing is >= 1mm.
    out = []
    for v in sorted(key(p) for p in coords):
        if not out or v - out[-1] > 1e-6:
            out.append(v)
    return out


class MaskMesh:
    def __init__(self, config):
        self.printer = config.get_printer()
        # default OFF: masking is an explicit opt-in (the shipped cfg
        # sets it True; a bare [mask_mesh] section must not silently
        # change meshing behavior)
        self.enable = config.getboolean('mask_enable', False)
        # unset => derived per calibrate from the adapted lattice
        # spacing (mg.derive_margin); an explicit value pins it.
        self.margin = config.getfloat('mask_margin', None, minval=0.0)
        self.margin_factor = config.getfloat('mask_margin_factor', 0.5,
                                            minval=0.0)
        self.margin_cap = config.getfloat('mask_margin_cap', 25.0,
                                          minval=0.0)
        self._last_margin = None
        self.verbose = config.getboolean('verbose', True)
        # how the mask decides where the object touches the bed (plan
        # 2026-12-03): 'polygon' is the shipped behavior, byte-identical
        # and the DEFAULT — the derived modes ship dark until the
        # Phase-2 real-device A/B flips the default (Cliff's gate).
        self.object_source = config.getchoice(
            'object_source', {name: name for name in OBJECT_SOURCES},
            default='polygon')
        self.gcode = self.printer.lookup_object('gcode')
        # per-run state
        self._polygons = []
        self._prime_polygons = []
        self._areas = None      # (path, area, start, tower) of layer 1
        self._adaptive = False
        self._adaptive_requested = False
        self._scan_method = False
        self._manual_method = False
        self._plan = None
        self._last_run = None
        self._hooks_ok = False
        self._gcmd = None
        self.printer.add_object('mask_mesh', self)
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        self.printer.register_event_handler("virtual_sdcard:reset_file",
                                            self._handle_reset_file)
        self.gcode.register_command(
            'MASKMESH_SET', self.cmd_MASKMESH_SET,
            desc="set polygons for shape-following mesh masking")
        self.gcode.register_command(
            'MASKMESH_STATUS', self.cmd_MASKMESH_STATUS,
            desc="report mask_mesh hook state and warranty status")
        self.gcode.register_command(
            'FIRST_LAYER_AREA', self.cmd_FIRST_LAYER_AREA,
            desc="read where the first layer of the loaded file prints")

    # ------------------------------------------------------------------

    def _status_run(self):
        # A DISABLED install never wraps start_probe, so no _last_run is
        # ever recorded — yet MASKMESH_STATUS must still explain itself
        # (fail-loud law). Production cannot reach _apply_mask when
        # disabled, so the documented reason is derived here rather than
        # recorded on a path only a test drives.
        if self._last_run is not None:
            return self._last_run
        if not self.enable:
            return {'masked': False, 'kept': 0, 'total': 0,
                    'reason': "mask_enable is False (stock meshing)"}
        return {'masked': False, 'kept': 0, 'total': 0}

    def get_status(self, eventtime):
        # report the LAST COMPLETED calibrate (the live plan slot is
        # cleared by finalize before the operator can read it)
        run = self._status_run()
        return {'enable': self.enable,
                'reason': run.get('reason'),
                # last run's effective margin; None = never masked,
                # no explicit margin configured (auto mode)
                'margin': (self._last_margin if self._last_margin
                           is not None else self.margin),
                'margin_auto': self.margin is None,
                'masked': run['masked'],
                'kept': run['kept'],
                'total': run['total'],
                # the source the LAST calibrate actually used (a derived
                # mode that fell back reports what RAN, never the config;
                # no object rule at all = 'none')
                'source': run.get('source', 'none'),
                'source_note': run.get('source_note'),
                # [min x, min y, max x, max y] of all that the file's
                # first layer prints and [x, y, z] where it begins, once
                # something has read it
                'first_layer_area': self._areas and self._areas[1],
                'first_layer_start': self._areas and self._areas[2]}

    def cmd_FIRST_LAYER_AREA(self, gcmd):
        # brims, supports and skirts reach outside the objects' outlines:
        # LINE_PURGE reads first_layer_area to stay clear of them, and
        # SMART_PARK waits over first_layer_start
        self._first_layer_areas()
        area = self._areas and self._areas[1]
        gcmd.respond_info(
            "First layer: X%.1f to X%.1f, Y%.1f to Y%.1f"
            % (area[0], area[2], area[1], area[3]) if area else
            "First layer: not known for this file")

    def cmd_MASKMESH_SET(self, gcmd):
        raw = gcmd.get('POLYGONS', '[]')
        try:
            polys = json.loads(raw)
        except json.JSONDecodeError as e:
            raise gcmd.error("mask_mesh: malformed POLYGONS json: %s" % e)
        if not isinstance(polys, list):
            raise gcmd.error("mask_mesh: POLYGONS must be a list")
        for i, ring in enumerate(polys):
            if (not isinstance(ring, list) or len(ring) < 3
                    or not all(isinstance(p, (list, tuple))
                               and len(p) >= 2 for p in ring)):
                raise gcmd.error("mask_mesh: polygon %d is not a ring of"
                                 " >=3 [x, y] points" % i)
            # coordinates must be finite numbers: a string slips through
            # the shape check and then TypeErrors inside geometry while a
            # calibrate is running (caught by review, 2026-12-08)
            for p in ring:
                if not all(isinstance(v, (int, float))
                           and not isinstance(v, bool)
                           and math.isfinite(v) for v in p[:2]):
                    raise gcmd.error("mask_mesh: polygon %d has a non-numeric"
                                     " coordinate" % i)
        self._polygons = polys

    def cmd_MASKMESH_STATUS(self, gcmd):
        ver = getattr(self.printer, 'get_klippy_git_version',
                      lambda: '')()
        run = self._status_run()
        gcmd.respond_info(
            "mask_mesh: hooks armed=%s enable=%s margin=%s\n"
            "klipper=%s known_good=%s\n"
            "last calibrate: masked=%s kept=%d/%d source=%s%s%s%s"
            % (self._hooks_ok, self.enable,
               ("auto (factor %.2f cap %.1f%s)"
                % (self.margin_factor, self.margin_cap,
                   (", derived %.2f on last masked run"
                    % self._last_margin)
                   if self._last_margin is not None else ""))
               if self.margin is None else "%.2f" % self.margin,
               ver or 'unknown',
               bool(ver) and any(str(ver).startswith(h)
                                for h in KNOWN_GOOD),
               run['masked'], run['kept'], run['total'],
               run.get('source', 'none'),
               "" if run.get('islands') is None
               else " islands=%d" % run['islands'],
               "" if not run.get('source_note')
               else " (%s)" % run['source_note'],
               "" if not run.get('reason') else
               " — " + run['reason']))

    # ------------------------------------------------------------------
    # connect-time seam verification (fail-loud)

    def _handle_connect(self):
        bedmesh = self.printer.lookup_object('bed_mesh', None)
        if bedmesh is None:
            if self.enable:
                raise self.printer.config_error(
                    "mask_mesh: no [bed_mesh] section configured")
            return
        bmc = bedmesh.bmc
        ph = bmc.probe_helper
        pm = _BedMeshView(bmc)
        for attr in ('points', 'substituted_indices', 'radius', 'origin',
                     'zero_reference_mode', 'zero_ref_pos',
                     'probe_helper'):
            if not hasattr(bmc, attr):
                raise self.printer.config_error(
                    "mask_mesh: bed_mesh internals changed: bed_mesh lacks"
                    " '%s'" % attr)
        seams = [
            (bmc, 'update_config', ('gcmd',)),
            (bmc, 'set_adaptive_mesh', ('gcmd',)),
            (bmc, 'generate_points', ('gcmd',)),
            (bmc, 'probe_finalize', ('positions',)),
            (ph, 'start_probe', ('gcmd',)),
            (ph, 'update_probe_points', ('points', 'min_points')),
        ]
        for owner, name, params in seams:
            target = getattr(owner, name, None)
            if target is None:
                raise self.printer.config_error(
                    "mask_mesh: bed_mesh internals changed: '%s' missing"
                    % name)
            sig = inspect.signature(target)
            missing = [p for p in params if p not in sig.parameters]
            if missing:
                raise self.printer.config_error(
                    "mask_mesh: bed_mesh internals changed: %s signature"
                    " lacks %s" % (name, missing))
            if name in owner.__dict__:
                raise self.printer.config_error(
                    "mask_mesh: foreign wrapper detected on '%s'" % name)
        # the round-bed guard is a POLICY, not a motion seam: a revision
        # without radius would silently probe lattice cells off a disc
        # bed — the exact hazard the mask exists to prevent. No
        # getattr(..., False) default at the use site.
        if not hasattr(pm, 'is_round'):
            raise self.printer.config_error(
                "mask_mesh: bed_mesh internals changed: probe manager"
                " lacks 'is_round' (round-bed guard unavailable)")
        self._hooks_ok = True
        if not self.enable:
            return
        # install wrappers
        orig_update_config = bmc.update_config
        orig_set_adaptive = bmc.set_adaptive_mesh
        orig_generate = bmc.generate_points

        def update_config_wrapper(gcmd):
            method = gcmd.get('METHOD', 'automatic').lower()
            self._scan_method = method == 'rapid_scan'
            self._manual_method = method == 'manual'
            self._gcmd = gcmd
            try:
                return orig_update_config(gcmd)
            finally:
                self._gcmd = None

        def set_adaptive_wrapper(gcmd):
            # record stock's INPUT separately from its verdict: ADAPTIVE=1
            # can be DECLINED by stock itself (no exclude_object section,
            # or zero objects yet — bed_mesh.py:453-462), and the fallback
            # reason must not then tell the user to pass ADAPTIVE=1 they
            # already passed (mask_mesh status must explain itself truthfully)
            self._adaptive_requested = gcmd.get_int('ADAPTIVE', 0) != 0
            tower_polys = []
            if self._adaptive_requested and self.enable:
                tower_polys = self._prime_tower_polygons()
            self._prime_polygons = tower_polys
            exc = self.printer.lookup_object('exclude_object', None)
            tower_obj = None
            if tower_polys and exc is not None:
                # Stock's adaptive bbox reads exclude_object.objects. Add
                # the tower for this call only so the mesh covers it; the
                # polygon is still applied by _live_polygons below.
                if exc.get_status().get('objects'):
                    tower_obj = {'name': '_MASK_PRIME_TOWER',
                                 'polygon': tower_polys[0]}
                    exc.objects.append(tower_obj)
            try:
                res = orig_set_adaptive(gcmd)
            finally:
                if tower_obj is not None:
                    exc.objects.remove(tower_obj)
            self._adaptive = bool(res)
            return res

        def generate_points_wrapper(*args, **kwargs):
            self._plan = None
            return orig_generate(*args, **kwargs)

        # masking is computed at the REAL CALIBRATE BOUNDARY: bed_mesh
        # cmd_BED_MESH_CALIBRATE -> generate_points -> update_config ->
        # probe_helper.start_probe. Diagnostic callers (bed_mesh dump ->
        # dump_calibration) reach update_config/generate_points but
        # NEVER start_probe, so they can no longer clobber the last-
        # calibrate record (round-2 audit HIGH).
        orig_start_probe = ph.start_probe
        if getattr(orig_start_probe, '__name__', None) != 'start_probe':
            raise self.printer.config_error(
                "mask_mesh: unexpected start_probe registrant")

        def start_probe_wrapper(*args, **kwargs):
            self._last_run = None
            # verbose console echo needs the CALIBRATE gcmd: update_config's
            # gcmd is already cleared by its finally at this point, so '
            # masked calibrate' / fallback lines reached only klippy.log
            # despite the cfg comment promising console echo. Bind this
            # call's gcmd for the masking phase, restore after.
            gcmd = args[0] if args else kwargs.get('gcmd')
            prev_gcmd = self._gcmd
            if gcmd is not None:
                self._gcmd = gcmd
            try:
                self._apply_mask(pm)
                return orig_start_probe(*args, **kwargs)
            finally:
                self._gcmd = prev_gcmd

        # bed_mesh wires probe_finalize into ProbePointsHelper as a BOUND
        # method at config init — patching bmc.probe_finalize is invisible
        # to the probe path (verified the hard way). The helper attribute
        # is the real seam; bed_mesh never reassigns it.
        fc = ph.finalize_callback
        if getattr(fc, '__name__', None) != 'probe_finalize' \
                or getattr(fc, '__self__', None) is not bmc:
            raise self.printer.config_error(
                "mask_mesh: unexpected finalize registrant on probe helper")
        bmc.update_config = update_config_wrapper
        bmc.set_adaptive_mesh = set_adaptive_wrapper
        bmc.generate_points = generate_points_wrapper
        ph.start_probe = start_probe_wrapper

        def finalize_shim(*args):
            # klipper revision split: probe.py invokes the callback as
            # cb(results) (<= v0.12) or cb(probe_offsets, results)
            # (v0.13+); the positions list is always the LAST argument
            # (probe.py: self.finalize_callback(self.probe_offsets,
            # results)). Forward everything else verbatim, including
            # the return value ("retry" protocol).
            plan = self._plan
            self._plan = None
            if plan is not None:
                xy = (
                    args[0][:2] if len(args) == 2 and ph.use_offsets else (0, 0)
                )
                args = args[:-1] + (self._expand(plan, pm, args[-1], xy),)
            return fc(*args)

        ph.finalize_callback = finalize_shim
        ver = getattr(self.printer, 'get_klippy_git_version', lambda: '')()
        if not any(str(ver).startswith(h) for h in KNOWN_GOOD):
            logging.warning(
                "mask_mesh: untested klipper version %s — masking active,"
                " seams verified" % ver)

    # ------------------------------------------------------------------
    # masking

    def _respond(self, msg):
        logging.info("mask_mesh: " + msg)
        if self.verbose and self._gcmd is not None:
            self._gcmd.respond_info("mask_mesh: " + msg)

    def _disable(self, reason, total=0, kept=None):
        # every unmasked fallback records WHY, and the REAL grid size,
        # with kept = cells actually probed — EVERY _disable path lets
        # stock probe its whole native lattice, so the default is
        # kept=total (round-2: kept=0/16 on a round bed read as 'probed
        # nothing' and the <3-cell row contradicted its own 'native
        # adaptive bbox probed' reason); a disabled run derives no
        # margin.
        self._last_run = {'masked': False, 'kept': total if kept is None
                          else kept, 'total': total, 'reason': reason,
                          'source': 'none'}
        self._last_margin = None
        self._respond(reason + " — masking disabled")

    def _handle_reset_file(self):
        self._prime_polygons = []
        self._areas = None

    def _first_layer_areas(self):
        """Where the loaded file's first layer prints and its prime tower's
        polygon, kept in _areas: read once per print."""
        if fl is None:
            return
        vsd = self.printer.lookup_object('virtual_sdcard', None)
        if vsd is None:
            return
        try:
            when = self.printer.get_reactor().monotonic()
            path = vsd.get_status(when).get('file_path')
        except Exception as exc:
            logging.info("mask_mesh: print file unreadable (%s)" % exc)
            return
        if self._areas is not None and self._areas[0] == path:
            return
        self._areas = None
        if not path:
            return
        try:
            areas = fl.parse_areas(str(path), tick=self._yield_tick())
        except fl.FirstLayerError as exc:
            logging.info("mask_mesh: first layer skipped: %s" % exc)
            return
        except Exception as exc:
            logging.info("mask_mesh: first layer parse aborted (%s)" % exc)
            return
        self._areas = (path,) + areas

    def _prime_tower_polygons(self):
        self._first_layer_areas()
        poly = self._areas and self._areas[3]
        if not poly:
            return []
        xs = [p[0] for p in poly]
        ys = [p[1] for p in poly]
        logging.info("mask_mesh: prime tower bbox[%.1f,%.1f-%.1f,%.1f]"
                     % (min(xs), min(ys), max(xs), max(ys)))
        return [poly]

    def _live_polygons(self):
        """Current EXCLUDE_OBJECT polygons plus the layer-1 prime tower
        footprint, mirroring what stock set_adaptive_mesh reads at
        calibrate time. None = no polygons (fall back to MASKMESH_SET)."""
        exc = self.printer.lookup_object('exclude_object', None)
        polys = []
        if exc is not None:
            objs = exc.get_status().get("objects", [])
            polys = [o["polygon"] for o in objs if o.get("polygon")]
        if self._prime_polygons:
            polys = list(polys) + list(self._prime_polygons)
        # empty live list must NOT shadow explicit MASKMESH_SET polygons
        # (an [exclude_object] with no objects defined yet otherwise
        # silently drops them and misattributes the reason)
        return polys or None

    def _yield_tick(self):
        # Chunked derivation (rig 2026-12-07: even ~475 ms bucketed
        # stalled the MCU 'Timer too close' mid-print): yields to the
        # reactor between work chunks so the live print's move timers
        # keep running. A raise here (e.g. pause during cancel)
        # aborts the derivation into the polygon-source fallback.
        reactor = self.printer.get_reactor()
        def tick():
            reactor.pause(reactor.NOW)
        return tick

    def _layer1_segments(self):
        """Layer-1 contact segments from the file under print
        (virtual_sdcard's status file_path). The calibrate runs from the
        print-start macro while the file sits on disk, and the parser
        stops at end-of-layer-1. Any failure returns
        (None, reason, starts): the caller applies the fallback policy
        (EVERY derived mode -> polygon source, the shipped and
        real-device-verified path; see _derivation_failure)."""
        if fl is None:
            return (None, "first_layer module missing (re-run install.sh)",
                    frozenset())
        vsd = self.printer.lookup_object('virtual_sdcard', None)
        if vsd is None:
            return None, "no [virtual_sdcard] configured", frozenset()
        try:
            # klippy's Printer.get_reactor is a METHOD (klippy.py:43):
            # getattr(printer,'get_reactor') is the bound function and
            # .monotonic() on it dies on any real printer (rig,
            # 2026-12-04 — hidden while fakes lacked the method)
            when = self.printer.get_reactor().monotonic()
            path = vsd.get_status(when).get('file_path')
        except Exception as exc:            # status surface moved
            return (None, "virtual_sdcard status unreadable (%s)" % exc,
                    frozenset())
        if not path:
            return None, "no print file loaded", frozenset()
        stats = {}
        try:
            segs = fl.parse_first_layer(str(path),
                                        tick=self._yield_tick(), stats=stats)
            return segs, None, stats.get("starts") or frozenset()
        except fl.FirstLayerError as exc:
            return None, str(exc), frozenset()
        except Exception as exc:      # e.g. reactor pause during cancel
            return None, "parse aborted (%s)" % exc, frozenset()

    def _apply_mask(self, pm):
        # live state takes precedence; MASKMESH_SET polygons are
        # consumed exactly once (no silent stale mask on a later
        # direct _BED_MESH_CALIBRATE)
        polys = self._live_polygons()
        if polys is None:
            polys = self._polygons
        self._polygons = []
        self._last_run = None
        base = pm.get_base_points()
        if not (self.enable and self._adaptive and polys):
            if not self.enable:
                reason = "mask_enable is False (stock meshing)"
            elif not self._adaptive:
                if self._adaptive_requested:
                    reason = ("ADAPTIVE requested but stock declined "
                              "adaptive meshing")
                else:
                    reason = "calibrate ran non-adaptive (pass ADAPTIVE=1 to mask)"
            else:
                reason = "no object polygons available"
            # stock-probes-everything fallback: 'kept' is the real
            # probed count — kept=0 read as 'probed nothing' (README
            # law: kept = cells actually probed)
            self._last_run = {'masked': False, 'kept': len(base),
                              'total': len(base), 'reason': reason}
            # a pre-check disable runs BEFORE any margin is derived: clear
            # the previous run's margin so it is never attributed to this
            # one (how-it-works diagnostics law; review-round-4 A-4)
            self._last_margin = None
            # round-2 F3: this path was fully silent while installation.md
            # promises 'grep mask_mesh klippy.log gives the detail' —
            # _disable's reasons reach the log via _respond, mirror that:
            # _respond logs unconditionally and echoes under verbose (start_probe
            # wrapper has bound _gcmd by now, so the echo has a home)
            self._respond(reason)
            return
        if self._scan_method:
            self._disable("rapid_scan method active", total=len(base))
            return
        if self._manual_method:
            self._disable("manual probe method", total=len(base))
            return
        if pm.substitutes:
            self._disable("faulty regions configured", total=len(base))
            return
        if pm.is_round:
            self._disable("round bed (lattice is not a full rectangle;"
                          " cells could be probed off-bed)", total=len(base))
            return
        if len(base) < 4:
            self._disable("grid too small", total=len(base))
            return
        xs = _unique_sorted(base, lambda p: p[0])
        ys = _unique_sorted(base, lambda p: p[1])
        if self.margin is None:
            margin = mg.derive_margin(xs, ys, self.margin_factor,
                                      self.margin_cap)
            mode = "auto"
        else:
            margin = self.margin
            mode = "fixed"
        self._last_margin = margin
        if mg.polygons_outside_lattice(xs, ys, polys, margin):
            self._disable("all polygons outside the mesh area (stale"
                          " defines or bad coords?)", total=len(base))
            return
        configured_source = self.object_source
        source = configured_source
        source_note = None
        islands_n = None
        fp_mem = segs = None
        poly_mem = None
        derived_detail = None
        if source != 'polygon':
            segs, why, starts = self._layer1_segments()
            if segs is not None:
                n_objs = len(polys) - len(self._prime_polygons)
                if n_objs > 1 and 0 < len(starts) < n_objs:
                    # Sequential ("by object") print: one contiguous
                    # layer-1 region holds only the first-printed
                    # object's contact (measured: a real 3-object
                    # by-object slice yields 3/49 kept, islands=1, while
                    # its by-layer twin yields 12 across 3 islands).
                    # Objects 2..N would be silently unprobed — refuse
                    # derived masking loudly instead.
                    segs = None
                    why = ("first layer covers %d of %d objects"
                           " (by-object/sequential print?)"
                           % (len(starts), n_objs))
            if segs is None:
                source = self._derivation_failure(configured_source, why)
                source_note = "fallback: %s" % why
        membership = path = None
        for _ in range(3):
            if source == 'polygon':
                try:
                    step = (fl.pacer(self._yield_tick())
                            if fl is not None else None)
                    membership = mg.build_membership(xs, ys, polys, margin,
                                                     tick=step)
                    forced = mg.ensure_min_coverage(membership, xs, ys,
                                                    polys, margin, tick=step)
                except Exception as exc:   # pause/cancel during the pass
                    self._disable("mask membership aborted (%s) — native"
                                  " adaptive bbox probed" % exc,
                                  total=len(base))
                    return
                if forced:
                    self._respond("min-coverage: %d nearest cell(s) kept"
                                  " for object(s) between lattice points"
                                  % len(forced))
            else:
                assert fl is not None   # _layer1_segments returned None otherwise
                # ONE truth table with the corpus instrument, shared
                # through first_layer.derived_masks; margin dilates BOTH
                # terms (Q3 ruling 2026-12-04 — polygon-only dilation
                # thins bridge-leg margins). ensure_min_coverage stays
                # polygon-path-only: its job (objects between lattice
                # points) is defined on polygons, and the instrument
                # never forced derived sets (parity, not omission).
                try:
                    fp_mem, hy_mem, dinfo = fl.derived_masks(
                        xs, ys, segs, polys, margin, tick=self._yield_tick())
                except Exception as exc:   # incl. pause-during-cancel
                    # same policy as a derivation failure: return to the
                    # proven polygon path rather than the maximal one;
                    # stale derived state must not leak into the polygon
                    # pass (the round-3 KeyError('polygon') regression)
                    note = "derived masks failed (%s)" % exc
                    self._respond("object_source '%s': %s — polygon"
                                  " source used %s"
                                  % (configured_source, note,
                                     _PROJECTION_CAVEAT))
                    source = 'polygon'
                    source_note = "fallback: %s" % note
                    fp_mem = poly_mem = islands_n = None
                    derived_detail = None
                    path = None
                    continue
                membership = {"footprint": fp_mem, "hybrid": hy_mem,
                              "island-bbox": dinfo["bbox_mem"]}[source]
                poly_mem = dinfo.get("poly_mem")
                islands_n = dinfo["islands"]
                derived_detail = (" segs=%d cells=%d islands=%d"
                                  " outside=%d" % (len(segs or []),
                                                   dinfo["cells"],
                                                   dinfo["islands"],
                                                   dinfo["outside"]))
            path = mg.plan_probe_path(membership)
            if len(path) >= 3:
                break
            self._respond("kept %d cells (<3) — growing margin to %.2f"
                          % (len(path), margin * 1.5))
            margin *= 1.5
        if len(path or []) < 3:
            # update_probe_points(min_points=3) would fail the whole
            # calibrate with a config error — degrade to the native
            # adaptive bbox (stock probes every cell of it), loudly.
            self._disable("mask selected %d cells (<3) after margin growth —"
                          " native adaptive bbox probed, every cell"
                          " measured" % len(path or []),
                          total=len(base))
            self._stamp_source(source, islands_n, source_note)
            return
        if fp_mem is not None and source != 'polygon':
            # containment evidence (Q1): how much first-layer contact
            # the polygons do NOT vouch for, and what this mode does
            # about it — the brim question made visible, never decided
            # silently. hybrid's AND trims; footprint/island-bbox keep.
            # (fp_mem is the "derived source actually ran" gate; the
            # source check is belt-and-braces — an in-loop fallback
            # clears it too.)
            if poly_mem is None:
                poly_mem = mg.build_membership(
                    xs, ys, polys, margin,
                    tick=fl.pacer(self._yield_tick()) if fl is not None
                    else None)
            outside = sorted((xs[c], ys[r])
                             for r in range(len(ys)) for c in range(len(xs))
                             if fp_mem[r][c] and not poly_mem[r][c])
            if outside:
                verdict = {
                    "footprint": "kept by the footprint (plastic's word)",
                    "hybrid": "dropped by the AND",
                    "island-bbox": "kept by the island boxes"}[source]
                self._respond("containment: %d contact cell(s) outside"
                              " every polygon (e.g. %.1f,%.1f) — %s"
                              % (len(outside), outside[0][0],
                                 outside[0][1], verdict))
        plan = mg.build_fill_plan(base, membership, path, xs, ys)
        if len(plan['path']) == len(base):
            # mask keeps everything: stock path, stock finalize — still
            # record WHY nothing was masked (fail-loud law: every
            # unmasked outcome explains itself in MASKMESH_STATUS)
            self._last_run = {'masked': False, 'kept': len(base),
                              'total': len(base),
                              'reason': "mask kept every lattice cell"}
            self._stamp_source(source, islands_n, source_note)
            return
        # re-issue the probe path through the PUBLIC api. Stock appends
        # the zero reference as the LAST path point in ZrefMode.PROBE
        # (bed_mesh get_std_path:1017) — keep that contract: strip any
        # trailing ref from the stock path and re-append exactly once.
        probe_path = [tuple(pt) for pt in plan['path']]
        zref_probe = pm.get_zero_ref_mode() == ZREF_MODE_PROBE
        if zref_probe:
            ref = tuple(pm.get_zero_ref_pos())
            if probe_path and probe_path[-1][:2] == ref[:2]:
                probe_path.pop()
            probe_path.append(ref)
        pm.probe_helper.update_probe_points(probe_path, 3)
        self._plan = dict(plan, base_points=base)
        self._last_run = {'masked': True, 'kept': len(plan['path']),
                          'total': len(base)}
        self._stamp_source(source, islands_n, source_note)
        self._respond("masked calibrate: %d/%d cells probed "
                      "(margin %.2f %s%s)"
                      % (len(plan['path']), len(base), margin, mode,
                         "" if source == 'polygon'
                         else " source=%s islands=%s"
                         % (source, islands_n)))
        # file-only run detail: greppable ground truth for first-layer
        # debugging (which cells, which polygons, what margin)
        bbox = "none"
        if polys:
            fx = [p[0] for ring in polys for p in ring]
            fy = [p[1] for ring in polys for p in ring]
            bbox = "%.1f,%.1f-%.1f,%.1f" % (min(fx), min(fy),
                                           max(fx), max(fy))
        logging.info("mask_mesh: run detail: %d polygon(s) bbox[%s];"
                     " margin %.2f %s; source=%s%s; probed cells: %s"
                     % (len(polys), bbox, margin, mode, source,
                        derived_detail or "",
                        " ".join("%.1f,%.1f" % (p[0], p[1])
                                 for p in plan['path'])))

    def _derivation_failure(self, configured, why):
        """Fallback policy for a derived source that could not run.

        EVERY derived mode falls back to the polygon source: polygon is
        the shipped, real-device-verified behavior, so a failure in the
        new derived path returns to the proven path rather than to the
        maximal one (the native adaptive bbox). The fallback is loud and
        carries the brim caveat — polygon probes the projection, so
        brim/raft contact OUTSIDE the objects is not measured (the Q1
        brim question, made visible, never decided silently).

        Returns 'polygon'; the caller records the reason as source_note.
        """
        self._respond("object_source '%s': first layer unavailable"
                      " (%s) — polygon source used %s"
                      % (configured, why, _PROJECTION_CAVEAT))
        return 'polygon'

    def _stamp_source(self, source, islands_n, source_note):
        # every post-resolution outcome says which source RAN — the
        # config key alone would lie after a fallback (status law)
        if self._last_run is not None:
            self._last_run['source'] = source
            if islands_n is not None:
                self._last_run['islands'] = islands_n
            if source_note:
                self._last_run['source_note'] = source_note

    def _expand(self, plan, pm, positions, xy_offsets=(0, 0)):
        probed = list(positions)
        # klipper revisions differ in the container: pre-v0.13 pass probe
        # results from manual_probe — `probe_result` NAMEDTUPLES, which ARE
        # tuples — while v0.13+ pass homing.probing_move() positions, plain
        # [x, y, z] LISTS. An isinstance(..., (list, tuple)) form test thus
        # misreads the namedtuple revision and emits plain lists, which
        # that revision's bed_mesh.probe_finalize rejects (p.bed_x) AFTER all
        # probing is paid for. Decide by ATTRIBUTE PRESENCE, then emit a
        # holder that revision's own reader understands.
        head = probed[0] if probed else None
        attr_form = head is not None and hasattr(head, 'bed_z')
        if attr_form:
            # bed_mesh of this revision reads p.bed_x/.bed_y/.bed_z, so hand
            # back our own attribute holder — probe_result itself carries
            # six fields (test_x/test_y/test_z) and is deliberately not
            # reconstructed.
            def xyz(p):
                return p.bed_x, p.bed_y, p.bed_z
        else:
            def xyz(p):
                return p[0], p[1], p[2]

        tail = None
        if pm.get_zero_ref_mode() == ZREF_MODE_PROBE:
            # stock put the ref probe last; the length contract below
            # counts mesh points only
            tail = probed.pop()
        if len(probed) != len(plan['path']):
            # self-protection (e.g. rapid_scan probed the full grid):
            # hand the raw list to stock, loudly
            self._respond("length mismatch (%d vs %d) — passthrough"
                          % (len(probed), len(plan['path'])))
            self._last_run = {'masked': False,
                              'kept': len(probed),
                              'total': len(plan['base_points']),
                              'reason': "finalize length mismatch —"
                                        " raw passthrough to stock"}
            return positions
        full = mg.expand_positions(plan['base_points'], plan,
                                   [xyz(p)[2] for p in probed])
        if attr_form:
            shim = [_ProbedPoint(x, y, z) for x, y, z in full]
        else:
            # The lattice is in bed coordinates. Kalico's list callback
            # expects toolhead XY and adds the probe offsets in probe_finalize.
            # The separate reference sample below is already in toolhead XY.
            dx, dy = xy_offsets
            shim = [[x - dx, y - dy, z] for x, y, z in full]
        if tail is not None:
            shim.append(tail)
        return shim


def load_config(config):
    return MaskMesh(config)
