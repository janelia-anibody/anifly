"""Check if .obj meshes have duplicate vertices or faces.

Example usage:

Check all .obj files in this directory:
python validate_mesh.py path/to/fruitfly/assets

Check one mesh:
python validate_mesh.py path/to/abdomen_1_body.obj
"""

import argparse
import os
from pathlib import Path

import numpy as np


def find_duplicate_vertices_exact(pos: np.ndarray) -> dict[int, np.ndarray]:
    """
    Args:
        pos: shape (num_vertices, 3).
    Returns:
        dict with duplicate zero-based vertex indices like
            {2: array([ 2,  4, 11, 12, 15, 19]), ...}
    """
    view = np.ascontiguousarray(pos).view(
        np.dtype((np.void, pos.dtype.itemsize * pos.shape[1]))
    ).ravel()
    _, first_idx, inv, counts = np.unique(view, return_index=True,
                                          return_inverse=True, return_counts=True)
    groups = {}
    for rep, count in zip(first_idx, counts):
        if count > 1:
            groups[int(rep)] = np.flatnonzero(inv == inv[rep])
    return groups


def find_duplicate_vertices_tol(pos: np.ndarray, tol: float):
    """
    Args:
        pos: shape (num_vertices, 3).
        tol: tolerance for near-duplicate detection.
    Returns:
        dict with duplicate zero-based vertex indices like
            {2: array([ 2,  4, 11, 12, 15, 19]), ...}
    """
    if tol <= 0:
        raise ValueError("tol must be > 0")
    q = np.floor(pos / tol + 0.5).astype(np.int64)
    view = np.ascontiguousarray(q).view(np.dtype((np.void, q.dtype.itemsize * 3))).ravel()
    _, first_idx, inv, counts = np.unique(view, return_index=True,
                                          return_inverse=True, return_counts=True)
    groups = {}
    for rep, count in zip(first_idx, counts):
        if count > 1:
            groups[int(rep)] = np.flatnonzero(inv == inv[rep])
    return groups


def find_duplicate_faces(idx: np.ndarray):
    """
    Args:
        idx: (T, 3) vertex indices of triangular faces.
    
    Returns:
        dict with indices of duplicate faces, like:
            {0: array([   0, 2915], 385: array([ 385, 2530]), ...)
    """
    if idx.ndim != 2 or idx.shape[1] != 3:
        raise ValueError("idx must be (T,3) triangles")
    key = np.sort(idx, axis=1)
    view = np.ascontiguousarray(key).view(np.dtype((np.void, key.dtype.itemsize * 3))).ravel()
    _, first_idx, inv, counts = np.unique(view, return_index=True,
                                          return_inverse=True, return_counts=True)
    groups = {}
    for rep, count in zip(first_idx, counts):
        if count > 1:
            groups[int(rep)] = np.flatnonzero(inv == inv[rep])
    return groups


def find_degenerate_faces(idx: np.ndarray) -> np.ndarray:
    """Find degenrate faces with repeated vertices (e.g. triangle collapsed to line)."""
    i0, i1, i2 = idx[:,0], idx[:,1], idx[:,2]
    return np.where((i0 == i1) | (i1 == i2) | (i2 == i0))[0]


def check_mesh_duplicates(pos: np.ndarray,
                          idx: np.ndarray,
                          tol: float | None = None,
                          ) -> dict:
    """
    Args:
        pos: (V, 3) vertex positions.
        idx: (T, 3) triangular face vertex indices.
        tol: optional tolerance for near-duplicate vertex detection.

    Returns:
        Dict with duplicate/degenerate info. Keys:
        ['duplicate_vertices_exact', 'duplicate_vertices_tol',
         'duplicate_faces', 'degenerate_faces']
    """
    rep = {}
    rep["duplicate_vertices_exact"] = find_duplicate_vertices_exact(pos)
    if tol is not None:
        rep["duplicate_vertices_tol"] = find_duplicate_vertices_tol(pos, tol)
    rep["duplicate_faces"] = find_duplicate_faces(idx)
    rep["degenerate_faces"] = find_degenerate_faces(idx)
    return rep


def _fix_idx(i: int, n: int) -> int:
    """OBJ uses 1-based; negative indices are relative to end."""
    return i-1 if i > 0 else n + i  # e.g., -1 -> n-1


def load_obj_pos_idx(path: str) -> tuple[np.ndarray[float], np.ndarray[int]]:
    """Read v/vt/vn/f lines.

    Faces using vt/vn are okay; we only keep the vertex-position indices.

    Args:
        path: Path to .obj mesh.
    
    Returns:
        pos: (V, 3), positions of vertices.
        idx: (T, 3) vertex indices of triangular faces.
    """
    pos = []
    faces = []  # list of lists of vertex-position indices per polygon

    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            if not line or line.startswith('#'): 
                continue
            parts = line.strip().split()
            if not parts:
                continue
            tag, vals = parts[0], parts[1:]

            if tag == 'v':
                if len(vals) < 3:
                    continue
                x, y, z = map(float, vals[:3])
                pos.append((x, y, z))

            elif tag == 'f':
                # tokens like: v | v/vt | v//vn | v/vt/vn
                # we only care about the 'v' index (first field before '/')
                poly = []
                for tok in vals:
                    v_str = tok.split('/')[0]
                    if v_str == '':
                        continue
                    poly.append(int(v_str))
                if len(poly) >= 3:
                    faces.append(poly)

            # ignore vt, vn, mtllib, usemtl, etc. for this checker

    pos = np.array(pos, dtype=np.float32) if pos else np.zeros((0,3), np.float32)

    # Resolve indices to 0-based and triangulate n-gons by fan
    tris = []
    for poly in faces:
        # convert to 0-based (handle negatives)
        vi = [_fix_idx(i, len(pos)) for i in poly]
        # fan triangulation: (0,1,2), (0,2,3), ...
        for j in range(1, len(vi)-1):
            tris.append((vi[0], vi[j], vi[j+1]))

    idx = np.array(tris, dtype=np.int32) if tris else np.zeros((0,3), np.int32)
    return pos, idx


if __name__ == "__main__":
    """
    Example usage:

    Check all .obj files in this directory:
    python validate_mesh.py path/to/fruitfly/assets

    Check one mesh:
    python validate_mesh.py path/to/abdomen_1_body.obj
    """

    parser = argparse.ArgumentParser()
    parser.add_argument('path', type=str,
                        help='Path to .obj mesh file or directory with multiple meshes.')
    parser.add_argument('--tol', type=float, default=None,
                        help='Tolerance for near-duplicate vertex detection.')
    args = parser.parse_args()

    path = args.path
    tol = args.tol

    if path.endswith('.obj'):
        meshes = [path]
    else:
        meshes = Path(path).glob('*.obj')

    num_good = 0
    num_total = 0
    for mesh in meshes:
        print(os.path.basename(mesh))
        pos, idx = load_obj_pos_idx(mesh)
        print(f'vertices: {pos.shape[0]}, triangles: {idx.shape[0]}')

        report = check_mesh_duplicates(pos, idx, tol=tol)
        good = True
        for k in report.keys():
            if len(report[k]) != 0:
                good = False
        if good:
            num_good += 1
        num_total += 1
        print('Mesh looks good :)' if good else 'DUPLICATES FOUND :(')
        if not good:
            dv_exact = sum(len(g)-1 for g in report['duplicate_vertices_exact'].values())
            df = sum(len(g)-1 for g in report['duplicate_faces'].values())
            print(f'   Exact duplicate vertices: {dv_exact}')
            if tol is not None:
                dv_tol = sum(len(g)-1 for g in report['duplicate_vertices_tol'].values())
                print(f'   Near-duplicate vertices (tol={tol}): {dv_tol}')
            print(f'   Duplicate faces (order-insensitive): {df}')
            print(f'   Degenerate faces: {report["degenerate_faces"].size}')

        print('')

    print('====== Summary ======')
    print('Meshes checked   :', num_total)
    print('Good meshes      :', num_good)
    print('All meshes valid :', num_total == num_good)
