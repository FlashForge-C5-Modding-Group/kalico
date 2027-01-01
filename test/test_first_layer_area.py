"""Where a file's first layer prints, for LINE_PURGE and SMART_PARK."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from klippy.extras import first_layer, mask_mesh

FILE = """G28
G1 X250 Y250 E9 ; the start G-code's own purge
;LAYER_CHANGE
G1 X0 Y0 E1
EXCLUDE_OBJECT_DEFINE NAME=a POLYGON=[[50,50],[60,50],[60,60]]
M83
G1 Z0.25 F600
G1 X30 Y40
;TYPE:Brim
G1 X80 Y40 E1
G3 X80 Y60 J10 E1
;TYPE:Outer wall
G1 X50 Y50 E1
G1 X200 Y200
;LAYER_CHANGE
G1 X5 Y5 E1
"""


@pytest.fixture
def mask(tmp_path):
    path = tmp_path / "a.gcode"
    path.write_text(FILE)
    sdcard = SimpleNamespace(
        path=str(path), get_status=lambda when: {"file_path": sdcard.path}
    )
    config = Mock()
    config.get_printer.return_value.lookup_object.side_effect = (
        lambda name, default=None: sdcard
        if name == "virtual_sdcard"
        else Mock()
    )
    mask = mask_mesh.MaskMesh(config)
    mask.sdcard = sdcard
    return mask


def test_all_that_the_first_layer_prints(mask):
    assert mask.get_status(0.0)["first_layer_area"] is None
    mask.cmd_FIRST_LAYER_AREA(Mock())
    status = mask.get_status(0.0)
    # the brim and the bulge of its arc, not the purges or the next layer
    assert status["first_layer_area"] == pytest.approx((30, 40, 90, 60))
    assert status["first_layer_start"] == (30, 40, 0.25)


def test_read_once_and_forgotten_after_the_print(mask, monkeypatch):
    read = Mock(wraps=first_layer.parse_areas)
    monkeypatch.setattr(mask_mesh.fl, "parse_areas", read)
    mask._prime_tower_polygons()
    mask.cmd_FIRST_LAYER_AREA(Mock())
    assert read.call_count == 1
    mask._handle_reset_file()
    assert mask.get_status(0.0)["first_layer_area"] is None


def test_a_file_without_layers_or_no_file(mask, tmp_path):
    other = tmp_path / "b.gcode"
    other.write_text("G1 X5 Y5 E1\n")
    for path in (str(other), None):
        mask.cmd_FIRST_LAYER_AREA(Mock())
        mask.sdcard.path = path
        mask.cmd_FIRST_LAYER_AREA(Mock())
        assert mask.get_status(0.0)["first_layer_start"] is None
        mask._handle_reset_file()
