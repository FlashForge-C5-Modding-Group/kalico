"""Deferred ACE 2 RFID application after a spool insert/swap.

Loads the relevant helpers/methods out of AFC_ACE.py without importing the
full Klipper extras stack, mirroring test_AFC_ACE_tag.py.
"""

from __future__ import annotations

import ast
import importlib
import os
import pathlib
import re
import sys
import types
import unittest
from typing import Any, Callable, Dict, Optional, Tuple
from unittest import mock

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'klippy' / 'extras'))
with mock.patch.dict(sys.modules, {'klippy': types.ModuleType('klippy'),
                                   'klippy.extras': types.ModuleType('klippy.extras'),
                                   'klippy.extras.latest_file_writer':
                                       importlib.import_module('latest_file_writer')}):
    tag_spools = importlib.import_module('AFC_ACE_tag_spools')

_SOURCE = pathlib.Path(__file__).resolve().parents[1] / 'klippy' / 'extras' / 'AFC_ACE.py'
_HELPER_NAMES = {'_BRAND_SKUS', 'TAG_NOZZLE_RANGE', 'TAG_BED_RANGE', 'rgb_array_to_hex',
                 'tag_brand', '_tag_temp', 'apply_filament_defaults'}
_METHOD_NAMES = {'_defer_factory_rfid', '_refresh_slot_inventory', '_store_slot_rfid',
                 '_clear_slot_inventory', '_watch_slot_tag', 'on_filament_insert',
                 '_tag_state', '_slot_uid', '_tag_spools', '_apply_tag_spool',
                 'remember_tag_spool', '_shared_rfid_ambiguous', '_read_slot_tag',
                 'cmd_AFC_ACE_RFID_RESCAN'}


def _load():
    source = _SOURCE.read_text(encoding='utf-8')
    tree = ast.parse(source)
    body = [node for node in tree.body
            if (isinstance(node, ast.FunctionDef) and node.name in _HELPER_NAMES)
            or (isinstance(node, ast.Assign)
                and any(getattr(t, 'id', None) in _HELPER_NAMES for t in node.targets))]
    ace_cls = next(node for node in tree.body
                   if isinstance(node, ast.ClassDef) and node.name == 'afcACE')
    methods = [node for node in ace_cls.body
               if isinstance(node, ast.FunctionDef) and node.name in _METHOD_NAMES]
    dummy = ast.ClassDef(name='DeferredACE', bases=[ast.Name(id='Base', ctx=ast.Load())],
                         keywords=[], body=methods, decorator_list=[])
    module = ast.Module(body=[ast.ImportFrom(module='__future__',
                                             names=[ast.alias(name='annotations')],
                                             level=0),
                              *body, dummy],
                        type_ignores=[])
    namespace = {
        'Any': Any, 'Callable': Callable, 'Dict': Dict, 'Optional': Optional,
        'Tuple': Tuple, 're': re, 'MODE_DIRECT': 'direct', 'AFCLane': Any,
        'AFCGcmd': Any, 'os': os, 'chip_uid': tag_spools.chip_uid,
        'TagSpools': tag_spools.TagSpools,
    }

    class Base:
        def on_filament_insert(self, lane, gcmd=None):
            self.base_insert_called = True

    namespace['Base'] = Base
    exec(compile(ast.fix_missing_locations(module), str(_SOURCE), 'exec'), namespace)
    return namespace


ace = _load()
DeferredACE = ace['DeferredACE']

PETG = {
    'sku': 'AHPTG-1', 'type': 'PETG', 'color': [200, 0, 0], 'brand': 'Anycubic',
    'rfid': 2, 'extruder_temp': {'min': 220, 'max': 260},
    'hotbed_temp': {'min': 70, 'max': 90},
}
PLA_PLUS = {
    'sku': 'AHPL-1', 'type': 'PLA+', 'color': [255, 255, 255], 'brand': 'Anycubic',
    'rfid': 2, 'extruder_temp': {'min': 190, 'max': 230},
    'hotbed_temp': {'min': 55, 'max': 65},
}


class Lane:
    def __init__(self, name='lane0'):
        self.name = name
        self.spool_id = None
        self.remember_spool = False
        self.prep_state = True
        self.material = ''
        self.color = ''
        self.extruder_temp = None
        self.bed_temp = None
        self.spool_vendor = ''
        self.weight = 0
        self.multi_color = []
        self.color_mode = ''
        self.auto_switch_triggered = False
        self.filament_name = ''
        self.filament_id = ''
        self._spool_request_generation = 0
        self._afc_tag_watch = None
        self._afc_rfid_slot_emptied = False
        self._afc_staged_spool_id = None
        self.sent = 0

    def send_lane_data(self):
        self.sent += 1

    def clear_lane_data(self):
        pass


class Reactor:
    def __init__(self):
        self.now = 0.0
        self.callbacks = []

    def monotonic(self):
        return self.now

    def pause(self, until):
        self.now = max(self.now, until)

    def register_callback(self, fn):
        self.callbacks.append(fn)

    def run_callbacks(self):
        while self.callbacks:
            pending = self.callbacks
            self.callbacks = []
            for fn in pending:
                fn(self.now)


class Logger:
    def __init__(self):
        self.messages = []

    def info(self, msg):
        self.messages.append(('info', msg))

    def warning(self, msg):
        self.messages.append(('warning', msg))

    def debug(self, msg):
        self.messages.append(('debug', msg))

    def error(self, msg):
        self.messages.append(('error', msg))


class Printer:
    def __init__(self):
        self.events = []

    def send_event(self, event, *args):
        self.events.append((event, args))


class Spool:
    def __init__(self, afc):
        self.afc = afc
        self.set_values_calls = []

    def clear_values(self, lane, *, cancel_lookups=True):
        lane.spool_id = None
        lane.material = ''
        lane.color = ''
        lane.multi_color = []
        lane.color_mode = ''
        lane.weight = 0
        lane.extruder_temp = None
        lane.bed_temp = None
        lane.spool_vendor = ''
        lane.filament_name = ''
        lane.filament_id = ''

    def _set_values(self, lane, gcmd=None):
        self.set_values_calls.append(lane)
        if not lane.remember_spool and lane.spool_id is None and not lane.color:
            lane.material = self.afc.default_material_type
            lane.weight = 1000

    def set_spoolID(self, lane, spool_id, gcmd=None):
        lane.spool_id = spool_id

    def _update_active_spool_if_current(self, lane):
        pass


class Afc:
    def __init__(self):
        self.default_material_type = 'PLA'
        self.default_color = None
        self.save_vars_calls = 0
        self.spoolman = None
        self.lanes = {}
        self.spool = Spool(self)

    def save_vars(self):
        self.save_vars_calls += 1


class Ace:
    def __init__(self, unit):
        self.unit = unit
        self.connected = True
        self.response = {}
        self.reads = []

    def get_filament_info(self, slot):
        self.reads.append((slot, self.unit.prep_done))
        return dict(self.response)


def make_unit(skip_factory_autostage=False, **values):
    unit = DeferredACE()
    unit.name = 'ACE_1'
    unit._uses_firmware_rfid = True
    unit.mode = 'direct'
    unit.insert_feed_to_toolhead = True
    unit.multiplex = False
    if skip_factory_autostage is not None:
        unit.skip_factory_autostage = skip_factory_autostage
    unit.SLOTS_PER_UNIT = 4
    unit.TAG_WATCH_S = 4.0
    unit.RESCAN_RECOGNIZE_S = 5.0
    unit.TAG_WATCH_INTERVAL_S = 1.0
    unit._slot_inventory = [{} for _ in range(4)]
    unit._slot_map = {'lane0': 0}
    unit._get_slot = lambda lane_name: unit._slot_map[lane_name]
    unit._cached_hw_status = {'status': 'ready', 'slots': [
        {'status': 'ready', 'slot_status': 'ready', 'rfid': 0}] * 4}
    unit._hw_status_time = 0.0
    unit._operation_active = False
    unit._toolhead_staged_set = set()
    unit._toolhead_staged = lambda: unit._toolhead_staged_set
    unit._shared_rfid_ambiguous = lambda slot: False
    unit._hub_load_suppressed = set()
    unit.reactor = Reactor()
    unit.logger = Logger()
    unit.printer = Printer()
    unit.afc = Afc()
    unit.ace = Ace(unit)
    unit._ace = unit.ace
    unit.prep_done = False
    unit.prep_post_load_calls = []

    def prep_post_load(lane, gcmd=None):
        unit.prep_post_load_calls.append((lane, gcmd))
        unit.prep_done = True
        # The factory insert cycle / staging feed has now refreshed the cache.
        unit.ace.response = unit.fresh_response
        unit._toolhead_staged_set.add(lane.name)

    unit.prep_post_load = prep_post_load
    unit.lane_illuminate_spool = lambda lane: None
    for name, val in values.items():
        setattr(unit, name, val)
    return unit


class DeferGateTests(unittest.TestCase):
    def test_ace2_default_factory_identify_enables_deferral(self):
        unit = make_unit(skip_factory_autostage=False)
        self.assertTrue(unit._defer_factory_rfid())

    def test_v1_ace_without_skip_attribute_is_never_deferred(self):
        unit = make_unit(skip_factory_autostage=None)
        self.assertFalse(hasattr(unit, 'skip_factory_autostage'))
        self.assertFalse(unit._defer_factory_rfid())

    def test_explicit_skip_factory_autostage_disables_deferral(self):
        unit = make_unit(skip_factory_autostage=True)
        self.assertFalse(unit._defer_factory_rfid())

    def test_only_direct_toolhead_staging_units_defer(self):
        for attr, value in (('mode', 'combined'), ('insert_feed_to_toolhead', False),
                            ('multiplex', True), ('_uses_firmware_rfid', False)):
            unit = make_unit(**{attr: value})
            self.assertFalse(unit._defer_factory_rfid(), attr)


class RefreshInventoryTests(unittest.TestCase):
    def test_returns_true_when_record_stored(self):
        unit = make_unit()
        unit.ace.response = dict(PLA_PLUS)
        self.assertTrue(unit._refresh_slot_inventory(0))
        self.assertEqual(unit._slot_inventory[0]['sku'], 'AHPL-1')

    def test_returns_false_when_disconnected_or_bad_slot(self):
        unit = make_unit()
        unit._ace.connected = False
        self.assertFalse(unit._refresh_slot_inventory(0))
        unit._ace.connected = True
        self.assertFalse(unit._refresh_slot_inventory(4))
        self.assertFalse(unit._refresh_slot_inventory(-1))

    def test_returns_false_when_ace_replies_non_dict(self):
        unit = make_unit()
        unit.ace.response = 'bad'
        self.assertFalse(unit._refresh_slot_inventory(0))


class DeferredInsertTests(unittest.TestCase):
    def test_swap_does_not_apply_previous_sku_and_applies_new_one_after_staging(self):
        unit = make_unit()
        unit._slot_inventory[0]['raw'] = dict(PETG)
        unit._slot_inventory[0].update(sku='AHPTG-1', material='PETG', rfid=2)
        unit._cached_hw_status['slots'][0] = {
            'status': 'ready', 'slot_status': 'ready', 'rfid': 0}
        unit.fresh_response = dict(PLA_PLUS)
        lane = Lane()
        lane._afc_rfid_slot_emptied = True

        unit.on_filament_insert(lane, gcmd='callback')

        # The stale PETG record must not have been applied before staging.
        self.assertNotEqual(lane.material, 'PETG')
        self.assertIsNone(lane.extruder_temp)
        self.assertEqual(unit.ace.reads, [])
        self.assertTrue(unit.prep_done)
        self.assertEqual(unit.afc.spool.set_values_calls, [lane])

        unit.reactor.run_callbacks()

        self.assertEqual(lane.material, 'PLA+')
        self.assertEqual(lane.extruder_temp, 210)
        self.assertEqual(lane.bed_temp, 60)
        self.assertEqual(unit.ace.reads, [(0, True)])

    def test_same_sku_reinsert_requires_fresh_status_evidence(self):
        for fresh_status in (False, True):
            with self.subTest(fresh_status=fresh_status):
                unit = make_unit()
                unit._slot_inventory[0]['raw'] = dict(PETG)
                unit._slot_inventory[0].update(sku='AHPTG-1', material='PETG', rfid=2)
                unit.fresh_response = dict(PETG)
                lane = Lane()
                lane._afc_rfid_slot_emptied = True

                unit.on_filament_insert(lane, gcmd='callback')
                if fresh_status:
                    unit._cached_hw_status['slots'][0] = {
                        'status': 'ready', 'slot_status': 'ready', 'rfid': 2}
                    unit._hw_status_time = unit.reactor.monotonic() + 1.0
                unit.reactor.run_callbacks()

                if fresh_status:
                    self.assertEqual(lane.material, 'PETG')
                    self.assertEqual(lane.extruder_temp, 240)
                else:
                    self.assertNotEqual(lane.material, 'PETG')
                    self.assertIsNone(lane.extruder_temp)
                    self.assertTrue(any('could not be confirmed' in msg
                                        for level, msg in unit.logger.messages))

    def test_same_sku_without_emptied_slot_is_not_applied(self):
        unit = make_unit()
        unit._slot_inventory[0]['raw'] = dict(PETG)
        unit._slot_inventory[0].update(sku='AHPTG-1', material='PETG', rfid=2)
        unit.fresh_response = dict(PETG)
        unit._cached_hw_status['slots'][0] = {
            'status': 'ready', 'slot_status': 'ready', 'rfid': 2}
        lane = Lane()
        lane._afc_rfid_slot_emptied = False

        unit.on_filament_insert(lane, gcmd='callback')
        unit._hw_status_time = unit.reactor.monotonic() + 1.0
        unit.reactor.run_callbacks()

        self.assertNotEqual(lane.material, 'PETG')
        self.assertIsNone(lane.extruder_temp)


if __name__ == '__main__':
    unittest.main()
