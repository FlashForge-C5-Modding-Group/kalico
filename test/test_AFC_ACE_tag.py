"""A tag the ACE firmware read fills its lane: material, colour, temps, brand."""

import ast
import pathlib
import re
import types
import unittest
from typing import Any, Callable, Dict, Optional, Tuple

_SOURCE = pathlib.Path(__file__).resolve().parents[1] / 'klippy' / 'extras' / 'AFC_ACE.py'
_NAMES = {'_BRAND_SKUS', 'TAG_NOZZLE_RANGE', 'TAG_BED_RANGE', 'rgb_array_to_hex', 'tag_brand',
          '_tag_temp', 'apply_filament_defaults'}


def _load():
    tree = ast.parse(_SOURCE.read_text(encoding='utf-8'))
    body = [node for node in tree.body
            if (isinstance(node, ast.FunctionDef) and node.name in _NAMES)
            or (isinstance(node, ast.Assign)
                and any(getattr(t, 'id', None) in _NAMES for t in node.targets))]
    namespace = {'Any': Any, 'Callable': Callable, 'Dict': Dict, 'Optional': Optional,
                 'Tuple': Tuple, 're': re}
    exec(compile(ast.Module(body=body, type_ignores=[]), str(_SOURCE), 'exec'), namespace)
    return types.SimpleNamespace(**{name: namespace[name] for name in _NAMES})


ace = _load()

# What _store_slot_rfid keeps for the spools read on the printer (OpenCubic 1.0.7)
ANYCUBIC_READ = {
    'material': 'PLA', 'color': [138, 141, 143], 'sku': 'AHPLSL-107', 'brand': '',
    'rfid': 2, 'extruder_temp': 210, 'extruder_temp_min': 190, 'extruder_temp_max': 230,
    'bed_temp': 60, 'bed_temp_min': 55, 'bed_temp_max': 65,
}
BAMBU_READ = {
    'material': 'PLA Basic', 'color': [255, 255, 255], 'sku': 'A00-W01', 'brand': '',
    'rfid': 2, 'extruder_temp': 675, 'extruder_temp_min': 850, 'extruder_temp_max': 500,
    'bed_temp': 75, 'bed_temp_min': 50, 'bed_temp_max': 100,
}


class Lane:
    def __init__(self, **values):
        self.material = ''
        self.color = ''
        self.extruder_temp = None
        self.bed_temp = None
        self.spool_vendor = ''
        self.sent = 0
        self.__dict__.update(values)

    def send_lane_data(self):
        self.sent += 1


class TagTests(unittest.TestCase):
    def test_anycubic_tag_fills_the_lane(self):
        lane = Lane()
        self.assertTrue(ace.apply_filament_defaults(lane, ANYCUBIC_READ))
        self.assertEqual((lane.material, lane.color, lane.extruder_temp, lane.bed_temp,
                          lane.spool_vendor), ('PLA', '#8a8d8f', 210, 60, 'Anycubic'))
        self.assertEqual(lane.sent, 1)

    def test_bambu_tag_brand_from_sku_and_no_garbage_nozzle_temp(self):
        lane = Lane(extruder_temp=None)
        ace.apply_filament_defaults(lane, BAMBU_READ)
        self.assertEqual((lane.material, lane.color, lane.spool_vendor, lane.extruder_temp,
                          lane.bed_temp), ('PLA Basic', '#ffffff', 'Bambu Lab', None, 75))

    def test_unknown_sku_keeps_the_lanes_brand(self):
        lane = Lane(spool_vendor='Elegoo')
        ace.apply_filament_defaults(lane, dict(ANYCUBIC_READ, sku='EL-PLA-WHITE'))
        self.assertEqual(lane.spool_vendor, 'Elegoo')
        self.assertEqual(lane.material, 'PLA')

    def test_the_tags_own_brand_wins(self):
        self.assertEqual(ace.tag_brand(dict(ANYCUBIC_READ, brand='Elegoo ')), 'Elegoo')

    def test_no_recognized_tag_leaves_the_lane(self):
        for rfid in (0, 1, 3, None):
            lane = Lane(material='PCTG', spool_vendor='generic')
            self.assertFalse(ace.apply_filament_defaults(lane, dict(ANYCUBIC_READ, rfid=rfid)))
            self.assertEqual((lane.material, lane.spool_vendor, lane.sent), ('PCTG', 'generic', 0))

    def test_black_tag_is_black(self):
        lane = Lane(color='#123456')
        ace.apply_filament_defaults(lane, dict(ANYCUBIC_READ, color=[0, 0, 0]))
        self.assertEqual(lane.color, '#000000')


if __name__ == '__main__':
    unittest.main()
