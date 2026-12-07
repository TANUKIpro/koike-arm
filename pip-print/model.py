"""OpenHands index PIP. Source coordinates and printable exports are in millimetres."""

import argparse
import hashlib
import json
from pathlib import Path

import manifold3d as md
import numpy as np
import trimesh
from scipy import ndimage

from wrap import Development, Envelope

HERE = Path(__file__).resolve().parent
SOURCE = HERE / "reference/mean_Index.stl"
SOURCE_SHA = "3b4f1fcfc0ec4a66c741b6b8a3d52f2822c8b50a13dbfa1edf9328b6eb1c2f6b"
PARTS = ["01_proximal_phalanx", "02_middle_phalanx", "03_tissue_net_flat"]
JIG = "04_alignment_cradle"
CAL = [
    "C1_proximal_bone_pair",
    "C2_proximal_TPU_pair",
    "C3_middle_bone_pair",
    "C4_middle_TPU_pair",
    "C5_bending_comb",
]
TISSUES = ("membrane", "checkrein", "plate", "accessory", "proper", "dorsal")
JIG_LIFT = 16.0
MOUNT_PITCH = 0.26


def solid(mesh):
    result = md.Manifold(md.Mesh(np.asarray(mesh.vertices, dtype="f"), np.asarray(mesh.faces, dtype="I")))
    if result.status() != md.Error.NoError or result.is_empty():
        raise ValueError(f"Invalid solid: {result.status()}")
    return result


def surface(shape):
    m = shape.to_mesh()
    return trimesh.Trimesh(m.vert_properties[:, :3], m.tri_verts, process=False)


def bones(middle_shift=0.0):
    if hashlib.sha256(SOURCE.read_bytes()).hexdigest() != SOURCE_SHA:
        raise ValueError("The attachment landmarks are registered to the OpenHands mean Index STL.")
    parts = sorted(trimesh.load_mesh(SOURCE).split(), key=lambda p: p.centroid[2])
    if len(parts) != 3 or not all(p.is_volume for p in parts):
        raise ValueError("Expected three separate closed OpenHands phalanges.")
    parts[1].apply_translation([0, 0, middle_shift])
    return parts[:2]


def height_maps(bone_meshes, xs, zs):
    """Rasterize the two envelopes of the original triangles along the insertion axis."""
    lo = np.full((len(xs), len(zs)), np.inf, dtype="f")
    hi = -lo.copy()
    for bone in bone_meshes:
        for a, b, c in bone.triangles:
            bx, by, bz = b - a
            cx, cy, cz = c - a
            det = bx * cz - bz * cx
            if abs(det) < 1e-10:
                continue
            ix = slice(*np.searchsorted(xs, [min(a[0], b[0], c[0]), max(a[0], b[0], c[0]) + 1e-7]))
            iz = slice(*np.searchsorted(zs, [min(a[2], b[2], c[2]), max(a[2], b[2], c[2]) + 1e-7]))
            x, z = xs[ix, None] - a[0], zs[None, iz] - a[2]
            u, v = (x * cz - z * cx) / det, (z * bx - x * bz) / det
            hit = (u >= -1e-6) & (v >= -1e-6) & (u + v <= 1.000001)
            y = a[1] + by * u + cy * v
            np.minimum(lo[ix, iz], y, out=lo[ix, iz], where=hit)
            np.maximum(hi[ix, iz], y, out=hi[ix, iz], where=hit)
    return lo[:, None, :], hi[:, None, :]


def comb(cfg):
    # Identical clear spans and widths, increasing thickness in the same order as the labels.
    shape = md.Manifold.cube((8, 24, 2.6))
    for i, key in enumerate(("membrane", "accessory", "proper", "plate")):
        beam = md.Manifold.cube((19, 3.0, cfg[key])).translate((7, 1.5 + 6 * i, 0))
        shape += beam
    # A single corner notch marks the thinnest finger by touch.
    notch = md.Manifold.cylinder(4, 2.1, 2.1, 40).translate((0, 0, -0.5))
    return surface(shape - notch)


def oval(x, y, rx, ry):
    return md.CrossSection.circle(1, 48).scale((rx, ry)).translate((x, y))


def band(stations):
    """Smooth-ended ribbon through successive elliptical sections in the open chart."""
    rings = [oval(*p) for p in stations]
    return md.CrossSection.batch_boolean(
        [md.CrossSection.batch_hull([a, b]) for a, b in zip(rings, rings[1:])], md.OpType.Add
    )


def cylinder(rx, ry, bottom, top, top_scale=1):
    return md.Manifold.cylinder(top - bottom, 1, top_scale, 64).scale((rx, ry, 1)).translate((0, 0, bottom))


def warped(shape, fn, pitch=0.46):
    return shape.refine_to_length(pitch).warp_batch(fn).as_original().simplify(0.010)


class Net:
    def __init__(self, cfg):
        self.cfg = cfg
        if not 0 <= cfg["middle_shift"] <= 1 or min(cfg[k] for k in TISSUES) < 0.75:
            raise ValueError("Check registered bone position and printable tissue thicknesses")
        if not (
            0.04 <= cfg["hole_clearance"] <= 0.28
            and 0.20 <= cfg["head_overhang"] <= 0.55
            and 0.01 <= cfg["shoulder_play"] <= 0.18
            and 0.3 <= cfg["seat_depth"] <= 0.85
            and 0.08 <= cfg["seat_clearance"] <= 0.40
            and 0.85 <= cfg["root"] <= 1.45
        ):
            raise ValueError("Direct fastener dimensions are outside the calibrated design family")
        self.original = bones(cfg["middle_shift"])
        self.solids = [solid(b) for b in self.original]
        self.env = Envelope(self.solids)
        # These broad end regions group only neighbouring fibre insertions. The seam is dorsolateral.
        self.anchors = {}
        for bone, heights in (("P", (12.4, 15.8, 14.1)), ("M", (27.3, 26.9, 27.2))):
            for label, deg, height in zip(
                ("palm", "left", "right", "back"),
                (0, -90, 90, 180),
                (heights[0], heights[1], heights[1], heights[2]),
            ):
                self.anchors[bone + "_" + label] = np.array([self.env.arc_at(deg, height), height])
        # Unskew each eyelet in its own surface tangent plane. Constant-chart ellipses
        # on these noncircular bones would squeeze the web between a dart and a hole.
        self.frames = {}
        for name, uv in self.anchors.items():
            offsets = np.array([[0.08, 0], [-0.08, 0], [0, 0.08], [0, -0.08]])
            xy = self.env.project(uv + offsets, np.zeros(4))
            jac = np.column_stack((xy[0] - xy[1], xy[2] - xy[3])) / 0.16
            self.frames[name] = np.linalg.inv(np.linalg.cholesky(jac.T @ jac).T)
        self.inverse = {name: np.linalg.inv(frame) for name, frame in self.frames.items()}
        self.rx, self.ry = 3.10, 2.83
        self.pads = {name: self.footprint(name, oval(0, 0, self.rx, self.ry)) for name in self.anchors}
        self.hole = np.array([1.10, 0.92]) + cfg["hole_clearance"]
        self.head = self.hole + cfg["head_overhang"]
        self.tissues = self.make_tissues()
        roots = md.CrossSection.batch_boolean(list(self.pads.values()), md.OpType.Add)
        holes = md.CrossSection()
        darts = md.CrossSection()
        for name in self.anchors:
            holes += self.footprint(name, oval(0, 0, *self.hole))
            away = -1 if name.startswith("P") else 1
            for side in (-1, 1):
                # Blunt open darts let the outside of a fan adjust to double curvature.
                slit = band([(side * 1.92, away * 1.70, 0.33, 0.33), (side * 1.92, away * 3.35, 0.42, 0.42)])
                darts += self.footprint(name, slit)
        regions = {name: region - roots - darts - holes for name, region in self.tissues.items()}
        pad_region = roots - darts - holes
        self.outline = pad_region + md.CrossSection.batch_boolean(list(regions.values()), md.OpType.Add)
        # One continuous foundation avoids coincident vertical faces between adjacent regions.
        thicknesses = [(region, cfg[k]) for k, region in regions.items()] + [(pad_region, cfg["root"])]
        first = min(t for _, t in thicknesses)
        layers = [self.outline.extrude(first)]
        for level in sorted({t for _, t in thicknesses if t > first}):
            section = md.CrossSection.batch_boolean([r for r, t in thicknesses if t >= level], md.OpType.Add)
            layers.append(section.extrude(level - first + 0.04).translate((0, 0, first - 0.04)))
            first = level
        self.reference = md.Manifold.batch_boolean(layers, md.OpType.Add).as_original().simplify(0.0001)
        if len(self.reference.decompose()) != 1:
            raise ValueError(
                f"Disconnected net: {[(round(b.volume(), 3), b.bounding_box()) for b in self.reference.decompose()]}"
            )
        paired = [(self.anchors[i + "_right"], self.anchors[i + "_back"]) for i in ("P", "M")]
        self.develop = Development(self.outline + holes, self.mounted, paired)

    def footprint(self, name, section):
        return section.transform(np.column_stack((self.frames[name], self.anchors[name])))

    def site(self, name, local):
        return self.anchors[name] + self.frames[name] @ local

    def make_tissues(self):
        def anatomical(stations):
            return band([(self.env.arc_at(angle, z), z, rx, ry) for angle, z, rx, ry in stations])

        mem = anatomical([(0, 12.5, 2.2, 1.2), (0, 15.7, 2.4, 1.2), (0, 18.9, 3.0, 1.2)])
        plate = anatomical(
            [(0, 18.7, 2.8, 1.1), (0, 20.4, 3.5, 1.3), (0, 23.9, 3.88, 1.45), (0, 26.9, 2.55, 1.3)]
        )
        proper, accessory, checkrein = (md.CrossSection() for _ in range(3))
        for sign in (-1, 1):
            lateral = lambda rows: anatomical([(sign * ang, z, rx, ry) for ang, z, rx, ry in rows])
            proper += lateral(
                [
                    (90, 15.8, 1.48, 1.4),
                    (91, 18.7, 2.03, 1.45),
                    (85, 23.0, 2.26, 1.6),
                    (87, 25.4, 2.05, 1.35),
                    (90, 26.9, 1.62, 1.2),
                ]
            ) - lateral([(91, 18.7, 0.50, 0.56), (89, 20.5, 0.57, 0.58), (85, 23.5, 0.55, 0.60)])
            accessory += lateral(
                [(89, 16.2, 0.83, 1.0), (71, 19.0, 0.87, 1.10), (46, 21.2, 1.04, 1.13), (23, 22.8, 1.20, 1.0)]
            )
            checkrein += lateral(
                [(10, 12.7, 0.81, 1.0), (28, 15.4, 0.83, 1.0), (32, 17.8, 0.87, 1.05), (27, 19.6, 1.03, 1.0)]
            )
        back = anatomical(
            [(180, 14.1, 2.00, 1.1), (180, 18.6, 2.28, 1.45), (180, 23.5, 2.46, 1.40), (180, 27.2, 2.0, 1.2)]
        )
        # Narrow webs at the two insertions keep the dorsal capsule on the right-hand wing.
        # The free span and the opposite dorsolateral edge stay open.
        for bone in ("P", "M"):
            side, dorsal = self.anchors[bone + "_right"], self.anchors[bone + "_back"]
            back += band([(*side, 0.92, 0.84), (*dorsal, 1.02, 0.84)])
        return dict(
            membrane=mem, checkrein=checkrein, plate=plate, accessory=accessory, proper=proper, dorsal=back
        )

    def base_height(self, uv):
        y = uv[:, 1]
        back_centre = np.interp(
            y, [14.1, 18.6, 23.5, 27.2], [self.env.arc_at(180, z) for z in (14.1, 18.6, 23.5, 27.2)]
        )
        fold = 1.45 * np.sin(np.pi * np.clip((y - 15.1) / 11.0, 0, 1)) ** 2
        gap = 0.29 + fold * np.exp(-(((uv[:, 0] - back_centre) / 3.7) ** 4))
        proximity = np.ones(len(uv)) * 3
        for name, centre in self.anchors.items():
            local = (uv - centre) @ self.inverse[name].T
            proximity = np.minimum(proximity, np.linalg.norm(local / [self.rx, self.ry], axis=1))
        blend = np.clip((1.73 - proximity) / 0.86, 0, 1)
        blend *= blend * (3 - 2 * blend)
        # The short lateral-to-dorsal web leaves a common shallow channel between its two roots.
        # Otherwise a ridge rises between adjacent seats and can lever one eyelet off its stud.
        for key in ("P", "M"):
            a, b = self.anchors[key + "_right"], self.anchors[key + "_back"]
            line = b - a
            along = np.clip(((uv - a) @ line) / np.dot(line, line), 0, 1)
            distance = np.linalg.norm(uv - (a + along[:, None] * line), axis=1)
            web = np.clip((2.65 - distance) / 1.55, 0, 1)
            blend = np.maximum(blend, web**2 * (3 - 2 * web))
        return gap * (1 - blend) - self.cfg["seat_depth"] * blend

    def mounted(self, points):
        uv = points[:, :2]
        return self.env.project(uv, self.base_height(uv) + points[:, 2])

    def finished_bones(self):
        cfg = self.cfg
        result = []
        shoulder = cfg["root"] + cfg["shoulder_play"]
        # A low chamfered head has a flat underside and a tapered pilot for opening a soft eyelet.
        stem = cylinder(1.10, 0.92, -0.60, shoulder + 0.04)
        brim = cylinder(*self.head, shoulder, shoulder + 0.20)
        pilot = cylinder(*self.head, shoulder + 0.20, shoulder + 0.83, 0.58)
        button = stem + brim + pilot
        for ix, bone in enumerate(self.solids):
            seats = md.CrossSection()
            buttons = []
            for name, centre in self.anchors.items():
                if name[0] != ("P", "M")[ix]:
                    continue
                zone = self.footprint(name, oval(0, 0, 1.82 * self.rx, 1.82 * self.ry))
                mouth = (self.outline + self.pads[name]).offset(cfg["seat_clearance"]) ^ zone
                # Cut the matching floor, including the ramp where a ribbon exits the seat.
                seats += mouth
                transform = np.eye(4)[:3].copy()
                transform[:2, :2], transform[:2, 3] = self.frames[name], centre
                buttons.append(warped(button.transform(transform), self.mounted, 0.30))
            key = ("P", "M")[ix]
            channel = band([(*self.anchors[key + "_" + region], 2.75, 2.75) for region in ("right", "back")])
            seats += self.outline.offset(cfg["seat_clearance"]) ^ channel
            cutter = seats.extrude(3.7).translate((0, 0, -0.075))
            bone -= warped(cutter, self.mounted, 0.28)
            result.append(
                md.Manifold.batch_boolean([bone, *buttons], md.OpType.Add).as_original().simplify(0.002)
            )
        return result

    def flat(self, shape):
        return warped(shape, self.develop.flatten)

    def test_strip(self, bone):
        lo = self.pads[bone + "_right"].bounds()[0] - 0.15
        hi = self.pads[bone + "_back"].bounds()[2] + 0.15
        y0, y1 = (10.5, 18.7) if bone == "P" else (24.4, 30.45)
        crop = md.Manifold.cube((hi - lo, y1 - y0, 4)).translate((lo, y0, -0.5))
        return self.reference ^ crop


def alignment_cradle(bone_meshes):
    # Built palm-up: (print x, y, z) = (source x, source z, lift - source y).
    # Removing the vertical sweep makes the two end saddles open along the lifting direction.
    base = md.Manifold.cube((7, 66.8, 2.4)).translate((-3.5, -19.6, 0))
    for bone, (lo, hi) in zip(bone_meshes, [(-19.5, -5.8), (36.2, 47.2)]):
        step = 0.12
        xs = np.arange(-8.8, 8.81, step)
        zs = np.arange(lo - 0.7, hi + 0.7, step)
        _, upper = height_maps([bone], xs, zs)
        dorsal = ndimage.maximum_filter(upper[:, 0, :], size=(7, 7))
        heights = np.minimum(JIG_LIFT + 0.2, JIG_LIFT - dorsal - 0.32)
        block = md.Manifold.cube((16.2, hi - lo, 1)).translate((-8.1, lo, 0))

        def carve(points):
            x, y, z = points.T
            top = ndimage.map_coordinates(
                heights, [(x - xs[0]) / step, (y - zs[0]) / step], order=1, mode="nearest"
            )
            return np.column_stack((x, y, z * top))

        base += warped(block, carve, 0.40)
    return base


def printable_mesh(shape):
    # STL welds coincident float32 vertices. A Boolean intersection can leave a double-faced sliver.
    mesh = surface(shape)
    mesh = trimesh.Trimesh(np.asarray(mesh.vertices, dtype="f"), mesh.faces, process=True)
    if not mesh.is_volume:
        pieces = sorted(mesh.split(only_watertight=False), key=lambda p: -len(p.faces))
        with np.errstate(divide="ignore", invalid="ignore"):
            only_slivers = all(len(p.faces) <= 2 and abs(p.volume) < 1e-6 for p in pieces[1:])
        if not pieces[0].is_volume or not only_slivers or abs(pieces[0].volume - shape.volume()) > 0.002:
            raise ValueError("Float32 export changed the solid topology")
        mesh = pieces[0]
    return mesh


def generate(out, cfg):
    job = Net(cfg)
    built = job.finished_bones()
    main = [*built, job.flat(job.reference), alignment_cradle(job.original)]
    test = []
    for bone, model, (low, high) in zip(("P", "M"), built, [(9.0, 19.6), (23.6, 30.7)]):
        stub = model.trim_by_plane((0, 0, 1), low).trim_by_plane((0, 0, -1), -high)
        test.extend([stub, job.flat(job.test_strip(bone))])
    for folder, names, shapes in (
        ("stl", [*PARTS, JIG], main),
        ("calibration", CAL, [*test, solid(comb(cfg))]),
    ):
        (out / folder).mkdir(parents=True, exist_ok=True)
        for name, shape in zip(names, shapes, strict=True):
            if shape.status() != md.Error.NoError or len(shape.decompose()) != 1:
                raise ValueError(f"Disconnected or invalid solid: {name}")
            printable_mesh(shape).export(out / folder / (name + ".stl"))
    return job


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=HERE)
    ap.add_argument("--design", type=Path, default=HERE / "design.json")
    args = ap.parse_args()
    generate(args.out, json.loads(args.design.read_text()))
