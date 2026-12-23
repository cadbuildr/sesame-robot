"""Validation: exact shape IoU + visual overlays against the reference.

:data:`PARTS` is the one list of validated parts (used by
``scripts/validate.py``, ``scripts/render_views.py`` and the tests): label,
factory, reference slug in ``reference/manifest.json``, printed or bought.

:func:`shape_iou` answers "is this the same solid?". Both meshes become closed
solids, their bounding-box centres are aligned, and the volume of the exact
boolean intersection is divided by that of the union (``manifold3d``), for the
best of the 24 axis-aligned rotations: the reference STLs keep each part's own
design axes. Mirror images do not match, so a left part scored against a right
one shows up.

:func:`overlay_views` draws filled orthographic silhouettes (XY / XZ / YZ) of
the reference (red) and the model (green) over each other: overlap is white.
"""

from __future__ import annotations

import itertools
import json
from dataclasses import dataclass
from functools import partial
from pathlib import Path
from typing import Any, Callable, Dict, Optional, Tuple

import numpy as np
import trimesh

from cadbuildr.electronics.boards.displays import OledModule
from cadbuildr.electronics.enclosures.panel_parts import PanelMountPart
from cadbuildr.robotics.servos import HobbyServo

from .cad.assemblies import case_screw
from .cad.constants import FACE_TILT_DEG, SERVO_MODEL
from .cad.electronics import Battery
from .cad.frame import SWITCH, BodyShell, BottomCover, FacePlate, InternalFrame
from .cad.leg import SesameFemur, SesameFoot

REFERENCE = Path(__file__).resolve().parents[2] / "reference"
IOU_GOAL = 0.97  # every printed part reaches it


@dataclass(frozen=True)
class Target:
    label: str
    factory: Callable[[], Any]
    slug: str  # row of reference/manifest.json
    kind: str  # "printed" | "bought"
    solids: Optional[Tuple[int, ...]] = None  # of a multi-part row (None: all)
    turn_z_deg: float = 0.0  # squares a reference modelled in its tilted seat


PARTS = (
    Target("internal_frame", InternalFrame, "internal_frame", "printed"),
    Target("bottom_cover", BottomCover, "bottom_cover", "printed"),
    Target("head_shell", BodyShell, "compound", "printed", (1,)),
    Target("face_plate", FacePlate, "compound", "printed", (0,), FACE_TILT_DEG),
    Target("femur_l1", SesameFemur, "femur_joint_l1", "printed"),
    Target("femur_l2", partial(SesameFemur, mirrored=True), "femur_joint_l2", "printed"),
    Target("femur_r1", partial(SesameFemur, mirrored=True), "femur_joint_r1", "printed"),
    Target("femur_r2", SesameFemur, "femurjoint_r2", "printed"),
    Target("foot_l3", partial(SesameFoot, mirrored=True), "foot_joint_l3", "printed"),
    Target("foot_l4", SesameFoot, "foot_joint_l4", "printed"),
    Target("foot_r3", SesameFoot, "foot_joint_r3", "printed"),
    Target("foot_r4", partial(SesameFoot, mirrored=True), "foot_joint_r4", "printed"),
    Target(
        "servo",
        partial(HobbyServo, model=SERVO_MODEL),
        "sg90_micro_servo_9g_tower_pro_1_pea",
        "bought",
    ),
    Target("battery", Battery, "14500_7_4v_800mah_li_ion_battery_pc003_v2", "bought"),
    Target("display", partial(OledModule, "0.96"), "oled_128x64_0_96_v1", "bought"),
    Target("switch", partial(PanelMountPart, SWITCH), "kcd1_b2_base", "bought"),
    # The upstream flat-head horn screw is not a closed solid: nothing to score.
    Target(
        "ear_screw",
        case_screw,
        "92000a011_passivated_18_8_stainless_steel_pan_head_phillips_screws",
        "bought",
    ),
)


def reference_files(target: Target, folder: Path = REFERENCE / "stl") -> list:
    """The reference STLs of ``target``, one per solid ([] when not extracted)."""
    if target.solids is not None:
        files = [Path(folder) / f"{target.slug}.{i}.stl" for i in target.solids]
        return files if all(f.exists() for f in files) else []
    return sorted(Path(folder).glob(f"{target.slug}.*.stl"))


def load_reference(target: Target, folder: Path = REFERENCE / "stl"):
    """``[mesh, ...]`` of the reference, one per solid."""
    meshes = [trimesh.load(f, file_type="stl") for f in reference_files(target, folder)]
    turn = trimesh.transformations.rotation_matrix(
        np.radians(target.turn_z_deg), [0, 0, 1]
    )
    for mesh in meshes:
        mesh.apply_transform(turn)
    return meshes


def manifest_rows(path: Path = REFERENCE / "manifest.json") -> Dict[str, dict]:
    """``reference/manifest.json`` rows by slug."""
    return {row["slug"]: row for row in json.loads(Path(path).read_text())}


@dataclass
class EnvelopeResult:
    """Axis-convention-free size check: sorted bbox extents + volume ratio."""

    bbox_ref: list
    bbox_gen: list
    vol_ref: Optional[float]
    vol_gen: float

    @property
    def bbox_ratio(self) -> list:
        return [
            g / r if r else float("nan") for g, r in zip(self.bbox_gen, self.bbox_ref)
        ]

    @property
    def vol_ratio(self) -> float:
        return self.vol_gen / self.vol_ref if self.vol_ref else float("nan")


def envelope_check(gen: trimesh.Trimesh, row: dict) -> EnvelopeResult:
    """Compare ``gen`` to a manifest row without the reference mesh."""
    return EnvelopeResult(
        bbox_ref=sorted(float(x) for x in row["size"]),
        bbox_gen=sorted(float(x) for x in gen.extents),
        vol_ref=row.get("volume"),
        vol_gen=abs(float(gen.volume)),  # signed sum: fine for closed multi-body meshes
    )


# ── Exact shape IoU ─────────────────────────────────────────────────────────
def solid(meshes):
    """One closed ``manifold3d`` solid of a mesh, or of a list of meshes.

    Raises ``ValueError`` when a piece is not a closed solid: a score computed
    without it would be wrong."""
    import manifold3d as m3

    def closed(mesh):
        raw = m3.Mesh(
            np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces, np.uint32)
        )
        raw.merge()
        try:
            out = m3.Manifold(raw)
        except m3.ManifoldError:
            return None
        ok = out.status() == m3.Error.NoError and out.volume() > 0
        return out if ok else None

    total = m3.Manifold()
    for mesh in meshes if isinstance(meshes, (list, tuple)) else [meshes]:
        for digits in (4, 3):  # decimals (mm) at which shared vertices are welded
            welded = mesh.copy()
            welded.merge_vertices(digits_vertex=digits)
            welded.update_faces(welded.nondegenerate_faces())
            whole = closed(welded)
            if whole:
                break
        pieces = [whole]
        if not whole:
            pieces = map(closed, welded.split(only_watertight=False, repair=False))
        for piece in pieces:
            if piece is None:
                raise ValueError("mesh has a piece that is not a closed solid")
            total += piece
    return total


def _rotations():
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1.0, -1.0), repeat=3):
            m = np.zeros((3, 4))
            m[range(3), perm] = signs
            if np.linalg.det(m[:, :3]) > 0:
                yield m


def _centred(body):
    lo_hi = np.array(body.bounding_box())
    return body.translate(list(-(lo_hi[:3] + lo_hi[3:]) / 2))


@dataclass
class IoUResult:
    iou: float
    vol_ref: float
    vol_gen: float
    rotation: np.ndarray  # 3x3, model axes -> reference axes

    @property
    def vol_ratio(self) -> float:
        return self.vol_gen / self.vol_ref

    def summary(self) -> str:
        return (
            f"IoU={self.iou:.4f}  vol model/ref={self.vol_ratio:.3f} "
            f"({self.vol_gen:.0f}/{self.vol_ref:.0f} mm^3)"
        )


def shape_iou(gen, ref) -> IoUResult:
    """Best exact IoU of ``gen`` vs ``ref`` (meshes, or lists of meshes) over
    the 24 axis-aligned rotations, bounding-box centres aligned."""
    a, b = _centred(solid(gen)), _centred(solid(ref))
    va, vb = a.volume(), b.volume()

    def score(m):
        common = (a.transform(m) ^ b).volume()
        return common / (va + vb - common)

    iou, best = max(((score(m), i) for i, m in enumerate(_rotations())))
    return IoUResult(iou, vb, va, list(_rotations())[best][:, :3])


# ── Visual silhouettes ──────────────────────────────────────────────────────
def _silhouette(
    mesh: trimesh.Trimesh, axis: int, res: int, extent: float
) -> np.ndarray:
    """Filled silhouette of the mesh projected along ``axis`` onto a res×res
    grid spanning [-extent/2, extent/2] in the other two axes."""
    keep = [i for i in range(3) if i != axis]
    pts = mesh.sample(60000) if len(mesh.faces) else mesh.vertices
    # rasterize triangle coverage via point sampling of faces for a filled look
    grid = np.zeros((res, res), dtype=bool)
    uv = pts[:, keep]
    ij = ((uv + extent / 2) / extent * (res - 1)).round().astype(int)
    ok = (ij >= 0).all(1) & (ij < res).all(1)
    ij = ij[ok]
    grid[ij[:, 1], ij[:, 0]] = True
    # dilate once to close sampling gaps
    g = grid.copy()
    g[1:, :] |= grid[:-1, :]
    g[:-1, :] |= grid[1:, :]
    g[:, 1:] |= grid[:, :-1]
    g[:, :-1] |= grid[:, 1:]
    return g[::-1]  # flip so +v points up


def overlay_views(
    gen: trimesh.Trimesh,
    ref: trimesh.Trimesh,
    out_png: str | Path,
    rotation: Optional[np.ndarray] = None,
    res: int = 220,
    title: str = "",
) -> Path:
    """Three orthographic overlays (XY/XZ/YZ): ref=red, gen=green, overlap=white.
    ``rotation``: the one :func:`shape_iou` found."""
    from PIL import Image, ImageDraw

    turn = np.eye(4)
    if rotation is not None:
        turn[:3, :3] = rotation
    ref_c, gen_c = ref.copy(), gen.copy()
    gen_c.apply_transform(turn)
    for mesh in (ref_c, gen_c):
        mesh.apply_translation(-mesh.bounding_box.centroid)

    extent = max(ref_c.extents.max(), gen_c.extents.max()) * 1.1
    pad, label_h = 8, 18
    tile = res
    canvas = Image.new(
        "RGB", (tile * 3 + pad * 4, tile + pad * 2 + label_h), (24, 24, 28)
    )
    draw = ImageDraw.Draw(canvas)
    names = ["XY (top)", "XZ (front)", "YZ (side)"]
    for k, axis in enumerate([2, 1, 0]):
        sr = _silhouette(ref_c, axis, res, extent)
        sg = _silhouette(gen_c, axis, res, extent)
        img = np.zeros((res, res, 3), dtype=np.uint8)
        img[sr] = [200, 60, 60]
        img[sg] = [60, 200, 80]
        img[sr & sg] = [240, 240, 240]
        x = pad + k * (tile + pad)
        canvas.paste(Image.fromarray(img), (x, pad + label_h))
        draw.text((x + 4, 4), names[k], fill=(200, 200, 200))
    if title:
        draw.text((pad, pad + label_h + tile + 2), title, fill=(180, 180, 180))
    Path(out_png).parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out_png)
    return Path(out_png)
