"""
Check that the model's meshes have no duplicate or degenerate elements.
"""

from pathlib import Path

import numpy as np
import pytest

MESH_DIR = Path(__file__).parent.parent / "fruitfly" / "assets" / "meshes"
MESH_PATHS = sorted(MESH_DIR.glob("*.obj"))


def _duplicate_rows(rows: np.ndarray) -> list[np.ndarray]:
    """
    Returns the row-index groups of `rows` that occur more than once.
    """
    _, inv, counts = np.unique(rows, axis=0, return_inverse=True, return_counts=True)
    return [np.flatnonzero(inv.ravel() == i) for i in np.flatnonzero(counts > 1)]


def _fix_index(i: int, n: int) -> int:
    """
    Converts a 1-based (or negative, end-relative) OBJ index to 0-based.
    """
    return i - 1 if i > 0 else n + i


def _load_obj(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """
    Reads a .obj mesh's vertex positions and triangulated faces.

    Faces using vt/vn are okay; only the vertex-position indices are kept,
    and n-gons are fan-triangulated.

    Returns:
        pos: (V, 3) vertex positions.
        idx: (T, 3) vertex indices of triangular faces.
    """
    pos: list[tuple[float, float, float]] = []
    faces: list[list[int]] = []
    with path.open(encoding="utf-8", errors="ignore") as f:
        for line in f:
            parts = line.split()
            if not parts or parts[0].startswith("#"):
                continue
            tag, vals = parts[0], parts[1:]
            if tag == "v" and len(vals) >= 3:
                x, y, z = map(float, vals[:3])
                pos.append((x, y, z))
            elif tag == "f":
                # Tokens look like: v | v/vt | v//vn | v/vt/vn.
                poly = [int(t.split("/")[0]) for t in vals if t.split("/")[0]]
                if len(poly) >= 3:
                    faces.append(poly)

    tris = []
    for poly in faces:
        vi = [_fix_index(i, len(pos)) for i in poly]
        tris.extend((vi[0], vi[j], vi[j + 1]) for j in range(1, len(vi) - 1))

    return (
        np.array(pos, dtype=np.float32).reshape(-1, 3),
        np.array(tris, dtype=np.int32).reshape(-1, 3),
    )


def test_meshes_found():
    assert MESH_PATHS, f"No .obj meshes found in {MESH_DIR}."


@pytest.mark.parametrize("mesh_path", MESH_PATHS, ids=lambda p: p.name)
def test_mesh_has_no_duplicates(mesh_path: Path):
    """
    Check a mesh has no duplicate vertices, duplicate or degenerate faces.
    """
    pos, idx = _load_obj(mesh_path)

    dup_vertices = _duplicate_rows(pos)
    dup_faces = _duplicate_rows(np.sort(idx, axis=1))
    degenerate = np.flatnonzero(
        (idx[:, 0] == idx[:, 1]) | (idx[:, 1] == idx[:, 2]) | (idx[:, 2] == idx[:, 0])
    )

    problems = []
    if dup_vertices:
        n = sum(len(g) - 1 for g in dup_vertices)
        problems.append(f"{n} exact duplicate vertices")
    if dup_faces:
        n = sum(len(g) - 1 for g in dup_faces)
        problems.append(f"{n} duplicate faces")
    if degenerate.size:
        problems.append(f"{degenerate.size} degenerate faces")

    assert not problems, (
        f"{mesh_path.name} ({len(pos)} vertices, {len(idx)} triangles): "
        + ", ".join(problems)
    )
