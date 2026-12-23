"""Render Foundation parts/assemblies through a kernel-api (STL) and shade them.

* :func:`render_stl` -- ``show_dag`` -> ``/v1/kernels/replicad/render``
  (``format=stl``). The kernel comes from ``CAD_COMPILE_API_BASE_URL`` (a local
  ``http://localhost:8087`` kernel-api, or the managed
  ``https://kernel-api.cadbuildr.com``, which needs ``CADBUILDR_API_KEY``).
* :func:`leaf_placements` -- every leaf part of a (nested) assembly with its
  world matrix, so an assembly renders part by part, coloured.
* :func:`shaded_views` -- lambertian multi-angle PNG of coloured meshes
  (headless matplotlib), the "look at it" check used by ``scripts/render_views.py``.

``trimesh`` / ``numpy`` / ``matplotlib`` are dev-only dependencies, imported
lazily.
"""

from __future__ import annotations

import io
import json
import os
from pathlib import Path
from typing import Any, Iterator, List, Sequence, Tuple

from cadbuildr.foundation.dag_utils import show_dag
from cadbuildr.foundation.coms.kernel_api import KernelApiClient

DEFAULT_KERNEL = "https://kernel-api.cadbuildr.com"


def geometry_dag(obj: Any) -> dict:
    """``show_dag(obj)`` without the ``library`` (``LibraryRef``) provenance
    deps: geometry only, which every kernel-api version renders."""
    dag = show_dag(obj)
    types = {v: k for k, v in dag["serializableNodes"].items()}
    refs = {k for k, n in dag["DAG"].items() if types.get(n["type"]) == "LibraryRef"}
    if refs:
        for node in dag["DAG"].values():
            if node.get("deps", {}).get("library") in refs:
                del node["deps"]["library"]
        for key in refs:  # its parameter nodes may be shared: leave them
            del dag["DAG"][key]
    return dag


def render_stl(
    obj: Any, out_path: str | Path | None = None, *, base_url: str | None = None
) -> bytes:
    """Render a Foundation object to binary STL bytes (optionally save to disk)."""
    dag = geometry_dag(obj)
    client = KernelApiClient(
        base_url=base_url or os.getenv("CAD_COMPILE_API_BASE_URL", DEFAULT_KERNEL)
    )
    stl = client.render(dag=dag, format="stl")
    if not isinstance(stl, (bytes, bytearray)):
        raise RuntimeError(f"Expected STL bytes, got {type(stl)}")
    if out_path is not None:
        Path(out_path).parent.mkdir(parents=True, exist_ok=True)
        Path(out_path).write_bytes(stl)
    return bytes(stl)


def load_mesh(obj: Any):
    """``render_stl`` as a ``trimesh.Trimesh``."""
    import trimesh

    return trimesh.load(io.BytesIO(render_stl(obj)), file_type="stl")


# ── Hierarchy ───────────────────────────────────────────────────────────────
def _matrix(position: Sequence[float], quaternion: Sequence[float]):
    import numpy as np

    w, x, y, z = quaternion
    m = np.eye(4)
    m[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    m[:3, 3] = position
    return m


_GROUPS = (
    "cadbuildr_projects.sesame_robot.cad.assemblies",
    "cadbuildr_projects.sesame_robot.cad.robot",
)


def leaf_placements(assembly: Any) -> Iterator[Tuple[Any, Any]]:
    """``(source part, world 4x4 matrix)`` for every leaf of ``assembly``.

    Recurses into this project's sub-assemblies (``SesameBody`` ...); any
    other component (a part, or a PCB assembly such as the ESP32 board) is a
    leaf rendered whole."""
    import numpy as np

    from cadbuildr.foundation.compute_functions import _SOURCE_COMPONENT_ATTR

    def walk(node: Any, parent: Any) -> Iterator[Tuple[Any, Any]]:
        for root in node.components:
            src = getattr(root, _SOURCE_COMPONENT_ATTR, None) or root
            world = parent @ _matrix(root.frame.position, root.frame.quaternion)
            if type(src).__module__ in _GROUPS and getattr(root, "components", None):
                yield from walk(root, world)
            else:
                yield src, world

    yield from walk(assembly, np.eye(4))


def _inputs(src: Any) -> dict:
    from cadbuildr.foundation.library import stamp_of

    return dict((stamp_of(src) or {}).get("inputs") or {})


def mesh_key(src: Any) -> str:
    """Cache key: same class + same library inputs -> same mesh."""
    return type(src).__name__ + json.dumps(_inputs(src), sort_keys=True)


def fresh_copy(src: Any) -> Any:
    """A new, unplaced instance of a placed library part (same inputs): a
    placed part would render where it sits in the assembly."""
    return type(src)(**_inputs(src))


def shaded_views(
    meshes: List[Tuple[Any, Sequence[float]]],
    out_png: str | Path,
    views=(("side", 6, -90), ("iso", 20, -55), ("front", 4, 0), ("top", 82, -90)),
    title: str = "",
) -> Path:
    """Lambertian shaded multi-angle PNG of ``[(trimesh, rgb), ...]``."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    light = np.array([0.35, -0.75, 0.55])
    light /= np.linalg.norm(light)
    tris, cols = [], []
    for mesh, rgb in meshes:
        tris.append(mesh.triangles)
        shade = 0.4 + 0.6 * np.clip(mesh.face_normals @ light, 0, 1)
        cols.append(np.clip(shade[:, None] * np.array(rgb)[None, :], 0, 1))
    tris_a = np.concatenate(tris)
    cols_a = np.concatenate(cols)
    tris_a = tris_a - tris_a.reshape(-1, 3).mean(0)
    r = np.abs(tris_a).max() * 1.02

    fig = plt.figure(figsize=(4.3 * len(views), 4.7), dpi=115)
    for i, (name, elev, azim) in enumerate(views):
        ax = fig.add_subplot(1, len(views), i + 1, projection="3d")
        ax.add_collection3d(
            Poly3DCollection(tris_a, facecolors=cols_a, edgecolors="none")
        )
        ax.set_xlim(-r, r)
        ax.set_ylim(-r, r)
        ax.set_zlim(-r, r)
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(elev=elev, azim=azim)
        ax.set_axis_off()
        ax.set_title(name, color="0.7", fontsize=10)
    if title:
        fig.suptitle(title, color="0.85", fontsize=13, y=0.05)
    fig.patch.set_facecolor("#17171b")
    fig.tight_layout()
    Path(out_png).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, facecolor="#17171b", bbox_inches="tight")
    plt.close(fig)
    return Path(out_png)
