# SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0
import numpy as np

__all__ = ["tessellate_unit_ellipsoid"]

# Each subdivision quadruples the faces. Two give 162 points, all of them on the convex hull,
# which is within the 255 vertices that PhysX supports for a hull.
SUBDIVISIONS = 2


def tessellate_unit_ellipsoid() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return the points, normals and triangles of a mesh that approximates any ellipsoid when it is scaled by the semi-axes.

    It is a subdivided icosahedron with the volume of the unit sphere, so that a density gives a scaled mesh the mass of
    the ellipsoid. If the points were on the unit sphere instead, the mesh would be smaller than the ellipsoid.
    """
    phi = (1 + np.sqrt(5)) / 2
    # The 12 vertices of an icosahedron are the cyclic permutations of (±1, ±phi, 0)
    points = np.array([(x, y, 0) for x in (-1, 1) for y in (-phi, phi)])
    points = np.concatenate([np.roll(points, shift, axis=1) for shift in range(3)])
    # Each of its 20 faces is a triple of adjacent vertices, which are 2 apart
    adjacent = np.isclose(np.linalg.norm(points[:, None] - points[None], axis=2), 2)
    faces = [(i, j, k) for i in range(12) for j in range(i + 1, 12) for k in range(j + 1, 12) if adjacent[i, j] and adjacent[j, k] and adjacent[i, k]]
    # Wind them counter-clockwise as seen from outside
    faces = np.array([(i, j, k) if np.linalg.det(points[[i, j, k]]) > 0 else (i, k, j) for i, j, k in faces])
    points /= np.linalg.norm(points, axis=1, keepdims=True)

    for _ in range(SUBDIVISIONS):
        edges = np.sort(faces[:, [[0, 1], [1, 2], [2, 0]]], axis=2).reshape(-1, 2)
        unique_edges, midpoints = np.unique(edges, axis=0, return_inverse=True)
        midpoints = midpoints.reshape(-1, 3) + len(points)
        new_points = points[unique_edges].sum(axis=1)
        points = np.concatenate([points, new_points / np.linalg.norm(new_points, axis=1, keepdims=True)])
        a, b, c = faces.T
        ab, bc, ca = midpoints.T
        faces = np.concatenate([np.stack(face, axis=1) for face in [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]])

    volume = np.linalg.det(points[faces]).sum() / 6
    return points * np.cbrt(4 / 3 * np.pi / volume), points, faces
