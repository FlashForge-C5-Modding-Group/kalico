"""ACE slot-state sync: insert/removal edge detection in _sync_slot_states.

Loads the method out of AFC_ACE.py without importing the full Klipper extras
stack, mirroring test_AFC_ACE_tag.py / test_AFC_ACE_rfid_defer.py.
"""

from __future__ import annotations

import ast
import pathlib
import unittest
from enum import Enum
from typing import Any, Dict, Optional

_SOURCE = pathlib.Path(__file__).resolve().parents[1] / 'klippy' / 'extras' / 'AFC_ACE.py'
_HELPER_NAMES = {'STALE_LOADED_EMPTY_S'}
_METHOD_NAMES = {'_sync_slot_states', '_defer_factory_rfid'}


class AFCLaneState(str, Enum):
    NONE = "None"
    ERROR = "Error"
    LOADED = "Loaded"
    TOOLED = "Tooled"
    TOOL_LOADED = "Tool Loaded"


def _load():
    source = _SOURCE.read_text(encoding='utf-8')
    tree = ast.parse(source)
    body = [node for node in tree.body
            if isinstance(node, ast.Assign)
            and any(getattr(t, 'id', None) in _HELPER_NAMES for t in node.targets)]
    ace_cls = next(node for node in tree.body
                   if isinstance(node, ast.ClassDef) and node.name == 'afcACE')
    methods = [node for node in ace_cls.body
               if isinstance(node, ast.FunctionDef) and node.name in _METHOD_NAMES]
    assert len(methods) == len(_METHOD_NAMES), 'method set changed in AFC_ACE.py'
    dummy = ast.ClassDef(name='SyncACE', bases=[], keywords=[], body=methods,
                         decorator_list=[])
    module = ast.Module(body=[ast.ImportFrom(module='__future__',
                                             names=[ast.alias(name='annotations')],
                                             level=0),
                              *body, dummy],
                        type_ignores=[])
    namespace = {
        'Any': Any, 'Dict': Dict, 'Optional': Optional, 'MODE_DIRECT': 'direct',
        'AFCLane': Any, 'AFCGcmd': Any, 'AFCLaneState': AFCLaneState,
    }
    exec(compile(ast.fix_missing_locations(module), str(_SOURCE), 'exec'), namespace)
    return namespace


ace = _load()
SyncACE = ace['SyncACE']
STALE_LOADED_EMPTY_S = ace['STALE_LOADED_EMPTY_S']


class Lane:
    def __init__(self, name='lane1'):
        self.name = name
        self.prep_state = True
        # insert_feed_to_toolhead stages every inserted lane, so a lane with a
        # spool in its slot is normally staged.
        self.loaded_to_hub = True
        self.tool_loaded = False
        self.load_to_hub = True
        self.status = AFCLaneState.LOADED
        self.spool_id = None
        self.hub_obj = None
        self.extruder_obj = None
        self._load_state = False
        self._afc_prep_done = True
        self._afc_rfid_slot_emptied = False
        self._afc_tag_watch = None
        self._load_suppressed = False


class Reactor:
    def __init__(self):
        self.now = 100.0

    def monotonic(self):
        return self.now


class Logger:
    def __init__(self):
        self.messages = []

    def info(self, msg):
        self.messages.append(('info', msg))

    def debug(self, msg):
        self.messages.append(('debug', msg))

    def warning(self, msg):
        self.messages.append(('warning', msg))

    def error(self, msg, **kwargs):
        self.messages.append(('error', msg))


class Spool:
    def set_active_spool(self, spool_id):
        pass


class Afc:
    def __init__(self):
        self.reactor = Reactor()
        self.current = None
        self.spool = Spool()
        self.save_vars_calls = 0

    def save_vars(self):
        self.save_vars_calls += 1


def make_unit(lane=None, **values):
    """A unit with one lane on slot 0, deferred-RFID config, nothing staged."""
    unit = SyncACE()
    unit.name = 'ACE_1'
    unit.SLOTS_PER_UNIT = 4
    unit.multiplex = False
    unit.mode = 'direct'
    unit._uses_firmware_rfid = True
    unit.insert_feed_to_toolhead = True
    unit.skip_factory_autostage = False
    unit._slot_inventory = [{} for _ in range(4)]
    unit._slot_map = {'lane1': 0}
    unit._get_slot = lambda name: unit._slot_map[name]
    unit.lanes = {}
    if lane is None:
        lane = Lane()
    unit.lanes[lane.name] = lane
    unit.lane = lane
    unit._prev_slot_states = {}
    unit._prev_states_stale = False
    unit._preloads_to_hub_on_insert = False
    unit._seen_empty_idle = set()
    unit._stage_attempted = set()
    unit._hub_load_suppressed = set()
    unit._unconfirmed_inserts = set()
    unit._empty_since = {}
    unit._operation_active = False
    unit._toolhead_staged_set = set()
    unit._toolhead_staged = lambda: unit._toolhead_staged_set
    unit.logger = Logger()
    unit.afc = Afc()
    unit.reactor = unit.afc.reactor
    unit._is_virtual_hub = lambda l: False
    unit._set_hub_state = lambda l, state: None
    unit._use_feed_assist = lambda l: False
    unit._start_feed_assist = lambda slot: None
    unit.lane_tool_loaded = lambda l, gcmd=None: None
    unit.lane_tool_loaded_idle = lambda l, gcmd=None: None
    unit.dispatched = []
    unit._dispatch_load_runout = (
        lambda l, eventtime, load_state, gcmd=None:
        unit.dispatched.append((l.name, load_state)))
    unit.unloaded = []

    def unload_lane_with_empty_slot(l, gcmd=None):
        # Mirrors the real method's side effects, which decide whether it can
        # fire again on the next poll.
        unit.unloaded.append(l.name)
        l._afc_rfid_slot_emptied = True
        l.loaded_to_hub = False
        l.prep_state = False
        l.status = AFCLaneState.NONE
        unit._prev_slot_states[l.name] = False
        unit._empty_since.pop(l.name, None)

    unit._unload_lane_with_empty_slot = unload_lane_with_empty_slot
    for name, val in values.items():
        setattr(unit, name, val)
    return unit


def removals(unit):
    """Runout dispatches only; a stale-loaded lane also dispatches loads."""
    return [name for name, load_state in unit.dispatched if not load_state]


def status(slot_status, unit_status='ready', rfid=2):
    """One ACE get_status frame with slot 0 in `slot_status`."""
    empty = {'status': 'empty', 'slot_status': 'ready', 'rfid': 0}
    return {
        'status': unit_status,
        'slots': [{'status': slot_status, 'slot_status': 'ready', 'rfid': rfid},
                  dict(empty), dict(empty), dict(empty)],
    }


class RemovalEdgeTests(unittest.TestCase):
    """A ready -> empty edge must survive a poll that refused to act on it."""

    def test_removal_while_unit_busy_is_dispatched_on_the_next_quiet_poll(self):
        unit = make_unit()
        unit._sync_slot_states(status('ready'), gcmd='test')
        self.assertEqual(removals(unit), [])
        self.assertTrue(unit._prev_slot_states['lane1'])

        # Spool pulled while the unit's dryer cycle reports busy: the removal
        # branch is skipped, so the edge must not be consumed.
        unit._sync_slot_states(status('empty', unit_status='busy'), gcmd='test')
        self.assertEqual(removals(unit), [])

        # Next quiet poll, slot still empty: now the removal must fire.
        unit._sync_slot_states(status('empty'), gcmd='test')
        self.assertEqual(removals(unit), ['lane1'])
        self.assertFalse(unit._prev_slot_states['lane1'])

    def test_re_baselining_frame_still_absorbs_an_empty_read(self):
        """A reconnect reports slots 'empty' for several polls with the spool
        still in place, so the re-baselining frame must take the empty read as
        the new baseline and fire no runout, now or later. A genuine removal
        across a reconnect is picked up by the STALE_LOADED_EMPTY_S fallback
        instead."""
        unit = make_unit()
        unit._sync_slot_states(status('ready'), gcmd='test')
        self.assertEqual(removals(unit), [])

        unit._prev_states_stale = True
        unit._sync_slot_states(status('empty'), gcmd='test')
        self.assertFalse(unit._prev_slot_states['lane1'])
        self.assertEqual(removals(unit), [])

        unit._sync_slot_states(status('ready'), gcmd='test')
        self.assertEqual(removals(unit), [])

    def test_insert_while_busy_is_still_baselined(self):
        """An empty -> ready edge during busy stays recorded, so the later
        quiet poll does not re-run the insert path."""
        unit = make_unit()
        unit._prev_slot_states['lane1'] = False
        unit.lane.status = AFCLaneState.NONE
        unit._sync_slot_states(status('ready', unit_status='busy'), gcmd='test')
        self.assertTrue(unit._prev_slot_states['lane1'])


class TransientRegressionTests(unittest.TestCase):
    """The guards exist to stop false runouts; they must keep working."""

    def test_transient_slot_states_never_fire_a_removal(self):
        for transient in ('shifting', 'feeding', 'unwinding'):
            with self.subTest(transient=transient):
                unit = make_unit()
                unit._sync_slot_states(status('ready'), gcmd='test')
                for _ in range(3):
                    unit._sync_slot_states(status(transient), gcmd='test')
                self.assertEqual(removals(unit), [])
                # Baseline untouched by a transient frame.
                self.assertTrue(unit._prev_slot_states['lane1'])
                unit._sync_slot_states(status('ready'), gcmd='test')
                self.assertEqual(removals(unit), [])

    def test_busy_empty_flicker_that_recovers_fires_no_removal(self):
        """The ACE flickers slots 'empty' mid-cycle; a spool that is still
        there when the unit goes quiet must not be treated as removed."""
        unit = make_unit()
        unit._sync_slot_states(status('ready'), gcmd='test')
        unit._sync_slot_states(status('empty', unit_status='busy'), gcmd='test')
        unit._sync_slot_states(status('ready', unit_status='busy'), gcmd='test')
        unit._sync_slot_states(status('ready'), gcmd='test')
        self.assertEqual(removals(unit), [])
        self.assertTrue(unit._prev_slot_states['lane1'])

    def test_staged_lane_is_not_cleared_while_busy(self):
        unit = make_unit()
        unit._sync_slot_states(status('ready'), gcmd='test')
        unit._sync_slot_states(status('empty', unit_status='busy'), gcmd='test')
        self.assertTrue(unit.lane.loaded_to_hub)


class StaleLoadedFallbackTests(unittest.TestCase):
    """The STALE_LOADED_EMPTY_S fallback must cover a staged lane, which is
    the only kind deferred-RFID units ever produce."""

    def _run_empty_polls(self, unit, seconds):
        start = unit.afc.reactor.now
        while unit.afc.reactor.now <= start + seconds:
            unit._sync_slot_states(status('empty'), gcmd='test')
            unit.afc.reactor.now += 5.0

    def test_staged_lane_over_an_empty_slot_is_eventually_unloaded(self):
        unit = make_unit()
        unit.lane.loaded_to_hub = True
        unit.lane.status = AFCLaneState.LOADED
        # No ready baseline: the removal edge was lost entirely.
        unit._prev_slot_states['lane1'] = False
        self._run_empty_polls(unit, STALE_LOADED_EMPTY_S + 5.0)
        self.assertEqual(unit.unloaded, ['lane1'])

    def test_unstaged_lane_over_an_empty_slot_is_still_unloaded(self):
        unit = make_unit()
        unit.lane.loaded_to_hub = False
        unit.lane.status = AFCLaneState.LOADED
        unit._prev_slot_states['lane1'] = False
        self._run_empty_polls(unit, STALE_LOADED_EMPTY_S + 5.0)
        self.assertEqual(unit.unloaded, ['lane1'])

    def test_tool_loaded_lane_is_never_unloaded_by_the_fallback(self):
        unit = make_unit()
        unit.lane.loaded_to_hub = True
        unit.lane.tool_loaded = True
        unit.lane.status = AFCLaneState.LOADED
        unit._prev_slot_states['lane1'] = False
        self._run_empty_polls(unit, STALE_LOADED_EMPTY_S + 20.0)
        self.assertEqual(unit.unloaded, [])

    def test_fallback_does_not_fire_before_the_timeout(self):
        unit = make_unit()
        unit.lane.loaded_to_hub = True
        unit.lane.status = AFCLaneState.LOADED
        unit._prev_slot_states['lane1'] = False
        self._run_empty_polls(unit, STALE_LOADED_EMPTY_S - 10.0)
        self.assertEqual(unit.unloaded, [])


if __name__ == '__main__':
    unittest.main()
