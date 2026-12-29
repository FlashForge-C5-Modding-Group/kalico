"""Compare masked and ordinary Kalico finalization with the same probe."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from klippy.extras import bed_mesh, mask_geometry, mask_mesh, probe


@pytest.mark.parametrize("xy", [(-13, -4), (6.25, -3.5), (0, 0)])
@pytest.mark.parametrize("use_offsets", [True, False])
@pytest.mark.parametrize("external_ref", [True, False])
def test_masked_coordinates_match_full_mesh(xy, use_offsets, external_ref):
    # Leave out one interior cell on a plane. Its row neighbours give
    # the exact midpoint, so both full and masked results must agree.
    xs, ys = [30, 50, 70], [60, 80, 100]
    base = [
        (x, y)
        for j, y in enumerate(ys)
        for x in (xs if j % 2 == 0 else xs[::-1])
    ]
    keep = [[True] * 3 for _ in ys]
    keep[1][1] = False
    path = mask_geometry.plan_probe_path(keep)
    plan = mask_geometry.build_fill_plan(base, keep, path, xs, ys)
    plan["base_points"] = base

    cal = bed_mesh.BedMeshCalibrate.__new__(bed_mesh.BedMeshCalibrate)
    cal.points = base
    cal.mesh_config = dict(
        x_count=3,
        y_count=3,
        mesh_x_pps=0,
        mesh_y_pps=0,
        algo="direct",
        tension=0.2,
    )
    cal.radius = cal.origin = cal._profile_name = None
    cal._save_profile = False
    cal.substituted_indices = {}
    cal.zero_reference_mode = (
        bed_mesh.ZrefMode.PROBE if external_ref else bed_mesh.ZrefMode.DISABLED
    )
    cal.zero_ref_pos = (120, 120) if external_ref else None
    meshes = []
    cal.bedmesh = SimpleNamespace(set_mesh=meshes.append)
    cal.gcode = Mock()
    ph = probe.ProbePointsHelper.__new__(probe.ProbePointsHelper)
    cal.probe_helper = ph
    ph.use_offsets = use_offsets
    ph.finalize_callback = cal.probe_finalize
    mask = mask_mesh.MaskMesh.__new__(mask_mesh.MaskMesh)
    mask.enable = True
    mask.printer = Mock()
    mask.printer.lookup_object.return_value = SimpleNamespace(bmc=cal)
    mask._handle_connect()

    def finalize(points, selected):
        dx, dy = xy if use_offsets else (0, 0)
        results = [[x - dx, y - dy, (x + 2 * y) / 1000] for x, y in points]
        if external_ref:
            results.append([120 - dx, 120 - dy, 0.15])
        mask._plan = selected
        ph.finalize_callback((*xy, 0.05), results)
        assert mask._plan is None
        return meshes[-1]

    full = finalize(base, None)
    masked = finalize(plan["path"], plan)
    assert masked.get_mesh_params() == full.get_mesh_params()
    assert masked.get_probed_matrix() == full.get_probed_matrix()
    assert masked.calc_z(50, 80) == pytest.approx(full.calc_z(50, 80))
    if use_offsets:
        assert masked.mesh_x_min == 30
        assert masked.mesh_y_min == 60
        assert masked.calc_z(50, 80) == pytest.approx(
            0.06 if external_ref else 0.16
        )
