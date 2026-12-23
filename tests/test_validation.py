"""Shape fidelity: every printed part against the upstream model, and the harness."""

import os

import pytest

trimesh = pytest.importorskip("trimesh")
np = pytest.importorskip("numpy")
pytest.importorskip("manifold3d")

from cadbuildr_projects.sesame_robot.render import geometry_dag, load_mesh  # noqa: E402
from cadbuildr_projects.sesame_robot.validation import (  # noqa: E402
    IOU_GOAL,
    PARTS,
    envelope_check,
    load_reference,
    manifest_rows,
    shape_iou,
)

PRINTED = [t for t in PARTS if t.kind == "printed"]
needs_kernel = pytest.mark.skipif(
    not os.environ.get("CAD_COMPILE_API_BASE_URL"), reason="needs a kernel-api"
)


def test_every_target_has_a_reference_row_and_builds():
    rows = manifest_rows()
    for target in PARTS:
        assert target.slug in rows, target.label
        assert geometry_dag(target.factory())["DAG"]


def test_all_twelve_printed_parts_are_scored():
    assert len(PRINTED) == 12
    slugs = {t.slug for t in PRINTED}
    assert sum(s.startswith("femur") for s in slugs) == 4
    assert sum(s.startswith("foot") for s in slugs) == 4


def test_geometry_dag_drops_library_refs():
    dag = geometry_dag(PARTS[0].factory())
    types = {v: k for k, v in dag["serializableNodes"].items()}
    assert not any(types[n["type"]] == "LibraryRef" for n in dag["DAG"].values())
    assert all("library" not in n.get("deps", {}) for n in dag["DAG"].values())


# ── The IoU itself, on shapes with a known answer ───────────────────────────
def _box(x, y, z):
    return trimesh.creation.box(extents=(x, y, z))


def _corner():
    """A chiral shape: three bars of different lengths meeting at a corner."""
    bars = []
    for k, length in enumerate((30.0, 20.0, 10.0)):
        extents = [4.0, 4.0, 4.0]
        extents[k] = length
        bar = trimesh.creation.box(extents=extents)
        shift = [0.0, 0.0, 0.0]
        shift[k] = length / 2 - 2.0
        bar.apply_translation(shift)
        bars.append(bar)
    return bars


def test_shape_iou_is_exact_and_finds_the_rotation():
    turned = _box(30, 10, 5)
    turned.apply_transform(
        trimesh.transformations.rotation_matrix(np.pi / 2, [0, 0, 1])
    )
    assert shape_iou(turned, _box(30, 10, 5)).iou == pytest.approx(1.0, abs=1e-4)
    # a 1 mm shorter box shares 29/30 of the volume
    assert shape_iou(_box(29, 10, 5), _box(30, 10, 5)).iou == pytest.approx(
        29 / 30, abs=1e-4
    )


def test_shape_iou_tells_a_mirror_image_apart():
    mirrored = _corner()
    for bar in mirrored:
        bar.apply_transform(np.diag([-1.0, 1.0, 1.0, 1.0]))
    assert shape_iou(_corner(), _corner()).iou == pytest.approx(1.0, abs=1e-4)
    assert shape_iou(mirrored, _corner()).iou < 0.95


def test_shape_iou_refuses_an_open_mesh():
    box = _box(10, 10, 10)
    box.update_faces(np.arange(len(box.faces)) > 0)
    with pytest.raises(ValueError, match="closed"):
        shape_iou(box, _box(10, 10, 10))


def test_envelope_check_ignores_axis_conventions():
    env = envelope_check(_box(30, 10, 5), {"size": [5.0, 30.0, 10.0], "volume": 1500.0})
    assert env.bbox_ratio == pytest.approx([1.0, 1.0, 1.0])
    assert env.vol_ratio == pytest.approx(1.0)


# ── The parts ───────────────────────────────────────────────────────────────
@needs_kernel
@pytest.mark.parametrize("target", PRINTED, ids=lambda t: t.label)
def test_printed_part_matches_the_reference(target):
    """Exact IoU above the goal; the volume alone without the reference STLs."""
    mesh = load_mesh(target.factory())
    ref = load_reference(target)
    if ref:
        assert shape_iou(mesh, ref).iou > IOU_GOAL
    elif target.solids is None:
        env = envelope_check(mesh, manifest_rows()[target.slug])
        assert env.vol_ratio == pytest.approx(1.0, abs=0.02)
    else:
        pytest.skip("needs reference/stl (scripts/extract_reference.py)")
