"""Reduce Tiangong 3 STL meshes, checking vertices and face centres in both directions.

Run in the separate mesh environment of assets/tiangong3/README.md. The error measures the
exported STL in metres. Keep the source mesh when no reduction meets the tolerance.
"""
import argparse
import csv
import hashlib
import shutil
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import igl
import meshoptimizer
import numpy as np
import trimesh
from scipy.spatial import cKDTree


def error(source, target, tol):
    samples = np.vstack((source.vertices, source.triangles_center))
    squared, _, _ = igl.point_mesh_squared_distance(samples, target.vertices, target.faces)
    return np.sqrt(squared.max()), samples[squared > tol**2]


def measure(src, out, mesh, saved, distance, tol):
    """Report a candidate only if its convex hull also meets the surface tolerance."""
    a, b = mesh.convex_hull, saved.convex_hull
    hull = max(error(a, b, np.inf)[0], error(b, a, np.inf)[0])
    if hull > tol:
        return None
    return (src.name, len(mesh.faces), len(saved.faces), distance, hull,
            np.max(abs(mesh.bounds - saved.bounds)), hashlib.sha256(src.read_bytes()).hexdigest(),
            hashlib.sha256(out.read_bytes()).hexdigest())


def reduce_mesh(src, dest):
    mesh = trimesh.load_mesh(src)
    tol = 0.0005 if any(k in src.stem for k in ("ankle", "wrist", "tcp")) else 0.001
    out = dest / src.name
    indices = mesh.faces.astype(np.uint32)
    points = mesh.vertices.astype(np.float32)
    result = np.empty_like(indices)
    tree = cKDTree(points)
    lock = np.zeros(len(points), dtype=np.uint8)
    # Preserve the extrema, then lock neighbourhoods where thin features would be lost.
    lock[points.argmin(axis=0)] = lock[points.argmax(axis=0)] = 1
    for scale in (0.5, 0.4, 0.3, 0.2, 0.1, 0.05):
        keep = lock[indices].any(axis=1)
        if keep.all():
            break
        n = meshoptimizer.simplify(
            result, indices[~keep].ravel(), points, target_index_count=1500, target_error=tol * scale,
            options=meshoptimizer.SIMPLIFY_ERROR_ABSOLUTE | meshoptimizer.SIMPLIFY_LOCK_BORDER)
        faces = np.vstack((indices[keep], result.ravel()[:n].reshape(-1, 3)))
        reduced = trimesh.Trimesh(points, faces)
        reduced.export(out)
        saved = trimesh.load_mesh(out)
        a, lost = error(mesh, saved, tol)
        b, added = error(saved, mesh, tol)
        if max(a, b) <= tol and np.max(abs(mesh.bounds - saved.bounds)) <= tol:
            row = measure(src, out, mesh, saved, max(a, b), tol)
            if row is not None:
                return row
        for ids in tree.query_ball_point(np.vstack((lost, added)), 3 * tol):
            lock[ids] = 1
    shutil.copyfile(src, out)
    return measure(src, out, mesh, mesh, 0., tol)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("source", type=Path)
    ap.add_argument("dest", type=Path)
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    files = sorted(args.source.glob("*.STL"))
    if not files or args.source.resolve() == args.dest.resolve():
        ap.error("give a source directory of STL files and a separate output directory")
    args.dest.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(args.jobs) as pool:
        writer = csv.writer(sys.stdout, lineterminator="\n")
        writer.writerow(("mesh", "source_faces", "faces", "max_sample_distance_m", "max_hull_sample_distance_m",
                         "bounds_max_m", "source_sha256", "asset_sha256"))
        writer.writerows(pool.map(reduce_mesh, files, [args.dest] * len(files)))


if __name__ == "__main__":
    main()
