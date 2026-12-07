"""Surface coordinates on the two OpenHands bones, and development of the connected tissue net."""

import numpy as np
from scipy import ndimage, sparse
from scipy.interpolate import RegularGridInterpolator
from scipy.sparse.linalg import factorized
from skimage.measure import points_in_poly


class Envelope:
    """At each axial station, s measures arc length from the palmar midline."""

    centre = np.array([0.3, 0.4])

    def __init__(self, solids):
        z = np.arange(7.5, 33.01, 0.15)
        angles = np.arange(180) * (2 * np.pi / 180) - np.pi
        unit = np.column_stack((np.sin(angles), -np.cos(angles)))
        delta = np.column_stack((14 * unit, np.zeros(len(angles))))
        radius = np.zeros((len(z), len(angles)))
        for j, height in enumerate(z):
            origin = np.r_[self.centre, height]
            for i, direction in enumerate(delta):
                hits = [h for bone in solids for h in bone.ray_cast(origin, origin + direction)]
                radius[j, i] = max((np.linalg.norm(h.position - origin) for h in hits), default=0)
        # Span the cleft without letting a ligament sink between the articular surfaces.
        a, b = np.searchsorted(z, [17.8, 24.9])
        bridge = np.linspace(radius[a], radius[b], b - a + 1)
        radius[a : b + 1] = np.maximum(radius[a : b + 1], bridge)
        radius = ndimage.gaussian_filter(radius, (0.8, 0.65), mode=("nearest", "wrap"))
        if radius.min() < 1:
            raise ValueError("Open or unregistered radial section")
        # Increasing angle continues past the back only on the positive side of the net.
        theta = np.arange(-540, 901, 2) * np.pi / 180
        ridx = np.arange(len(theta)) % len(angles)
        s_grid = np.arange(-22, 49.01, 0.10)
        self.z, self.s = z, s_grid
        xy = np.empty((len(z), len(s_grid), 2))
        angle_table = np.empty_like(xy[:, :, 0])
        distances = []
        for j, r in enumerate(radius):
            ring = r[ridx, None] * unit[ridx]
            length = np.r_[0, np.cumsum(np.linalg.norm(np.diff(ring, axis=0), axis=1))]
            length -= length[270]
            distances.append(length)
            angle_table[j] = np.interp(s_grid, length, theta)
            for k in range(2):
                xy[j, :, k] = np.interp(s_grid, length, ring[:, k])
        self.arc = RegularGridInterpolator((z, theta), distances, bounds_error=True)
        # Moving along a radial ray keeps re-entrant surface normals from folding a thick ribbon.
        # Correct the offset for the local slope, with a cap at sharp creases.
        dz, ds = np.gradient(xy, z, s_grid, axis=(0, 1))
        normal = np.cross(
            np.dstack((ds, np.zeros_like(angle_table))), np.dstack((dz, np.ones_like(angle_table)))
        )
        unit_xy = xy / np.linalg.norm(xy, axis=2, keepdims=True)
        cosine = np.sum(normal[:, :, :2] * unit_xy, axis=2) / np.linalg.norm(normal, axis=2)
        scale = ndimage.gaussian_filter(1 / np.clip(cosine, 0.60, 1), (2.0, 2.7))
        self.lookup = RegularGridInterpolator(
            (z, s_grid), np.dstack((xy, unit_xy * scale[:, :, None], angle_table))
        )

    def arc_at(self, degrees, z):
        return float(self.arc([[z, np.deg2rad(degrees)]])[0])

    def project(self, uv, heights):
        data = self.lookup(uv[:, ::-1])
        xy = self.centre + data[:, :2] + np.asarray(heights).reshape(-1, 1) * data[:, 2:4]
        return np.column_stack((xy, uv[:, 1]))


class Development:
    """Unroll the mid-surface by fitting planar edge lengths on the actual cut-out net."""

    def __init__(self, outline, mounted, pairs):
        pitch = 0.34
        lo_x, lo_y, hi_x, hi_y = outline.bounds()
        self.x = np.arange(lo_x - 1.5, hi_x + 1.8, pitch)
        self.y = np.arange(lo_y - 1.5, hi_y + 1.8, pitch)
        xx, yy = np.meshgrid(self.x, self.y)
        uv = np.column_stack((xx.ravel(), yy.ravel()))
        inside = np.zeros((len(self.y) - 1) * (len(self.x) - 1), dtype=bool)
        centres = np.column_stack(((xx[:-1, :-1] + pitch / 2).ravel(), (yy[:-1, :-1] + pitch / 2).ravel()))
        for loop in outline.offset(0.32).to_polygons():
            inside ^= points_in_poly(centres, loop)
        gr = np.arange(len(uv)).reshape(xx.shape)
        cells = np.stack((gr[:-1, :-1], gr[:-1, 1:], gr[1:, 1:], gr[1:, :-1]), axis=-1)
        cells = cells.reshape(-1, 4)[inside]
        active, cells = np.unique(cells, return_inverse=True)
        cells = cells.reshape(-1, 4)
        triangles = np.vstack((cells[:, [0, 1, 2]], cells[:, [0, 2, 3]]))
        points = uv[active]
        reference = mounted(np.column_stack((points, np.full(len(points), 0.55))))
        # Flatten each 3D triangle exactly. Locally rotate these triangles in the plane
        # during the global fit so small pieces of the net cannot simply flip over.
        tri = reference[triangles]
        ab, ac = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
        ab_len = np.linalg.norm(ab, axis=1)
        foot = np.sum(ab * ac, axis=1) / ab_len
        height = np.linalg.norm(np.cross(ab, ac), axis=1) / ab_len
        rest = np.zeros((len(triangles), 3, 2))
        rest[:, 1, 0], rest[:, 2, 0], rest[:, 2, 1] = ab_len, foot, height
        rest_edges = np.roll(rest, -1, axis=1) - rest
        edges = np.stack((triangles, np.roll(triangles, -1, axis=1)), axis=2).reshape(-1, 2)
        grid_count = len(edges)
        lengths = np.linalg.norm(rest_edges, axis=2).ravel()
        # Give the narrow right-to-back web on each bone its measured surface length.
        paired_edges, paired_lengths = [], []
        for start, end in pairs:
            stations = np.linspace(start, end, 5)
            nodes = [np.linalg.norm(points - v, axis=1).argmin() for v in stations]
            for a, b in [*zip(nodes, nodes[1:]), (nodes[0], nodes[-1])]:
                line = np.linspace(points[a], points[b], 31)
                curve = mounted(np.column_stack((line, np.full(len(line), 0.55))))
                paired_edges.append((a, b))
                paired_lengths.append(np.linalg.norm(np.diff(curve, axis=0), axis=1).sum())
        edges = np.vstack((edges, paired_edges))
        lengths = np.r_[lengths, paired_lengths]
        weights = np.r_[np.ones(grid_count), np.full(len(paired_lengths), 5.0)]
        rows = np.repeat(np.arange(len(edges)), 2)
        inc = sparse.csr_matrix(
            (np.tile([-1.0, 1.0], len(edges)), (rows, edges.ravel())), shape=(len(edges), len(points))
        )
        free = inc[:, 1:]
        weighted = free.multiply(weights[:, None] ** 2).T.tocsr()
        solve = factorized((weighted @ free).tocsc())
        flat = points - points[0]
        for _ in range(360):
            current = inc @ flat
            local = current[:grid_count].reshape(-1, 3, 2)
            dot = np.sum(rest_edges * local, axis=(1, 2))
            cross = np.sum(rest_edges[:, :, 0] * local[:, :, 1] - rest_edges[:, :, 1] * local[:, :, 0], axis=1)
            scale = np.hypot(dot, cross)
            cosine, sine = (dot / scale)[:, None], (cross / scale)[:, None]
            rx, ry = rest_edges[:, :, 0], rest_edges[:, :, 1]
            rotated = np.stack((cosine * rx - sine * ry, sine * rx + cosine * ry), axis=2).reshape(-1, 2)
            other = current[grid_count:]
            target = np.vstack(
                (rotated, other * (lengths[grid_count:] / np.linalg.norm(other, axis=1))[:, None])
            )
            updated = solve(weighted @ target)
            change = np.max(np.abs(updated - flat[1:]))
            flat[1:] = updated
            if change < 0.00007:
                break
        quad = flat[cells]
        signed = lambda a, b: a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]
        orientation = np.minimum(
            signed(quad[:, 1] - quad[:, 0], quad[:, 2] - quad[:, 0]),
            signed(quad[:, 2] - quad[:, 0], quad[:, 3] - quad[:, 0]),
        )
        if orientation.min() <= 0:
            raise ValueError(
                f"Development inversion at {points[cells[orientation.argmin()]].mean(axis=0)}, "
                f"minimum signed cell area {orientation.min():.4f}"
            )
        ratio = (lengths / np.linalg.norm(inc @ flat, axis=1))[:grid_count]
        self.strain = {
            k: round(float(v), 4)
            for k, v in zip(
                ("minimum", "p05", "median", "p95", "maximum"), np.percentile(ratio, [0, 5, 50, 95, 100])
            )
        }
        displacement = np.zeros((len(uv), 2))
        displacement[active] = flat + points[0] - points
        missing = np.ones(len(uv), dtype=bool)
        missing[active] = False
        near = ndimage.distance_transform_edt(
            missing.reshape(xx.shape), return_distances=False, return_indices=True
        )
        field = displacement.reshape((*xx.shape, 2))[tuple(near)]
        self.offset = RegularGridInterpolator((self.y, self.x), field, bounds_error=True)

    def flatten(self, vertices):
        uv = vertices[:, :2]
        return np.column_stack((uv + self.offset(uv[:, ::-1]), vertices[:, 2]))
