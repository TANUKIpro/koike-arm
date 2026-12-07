"""Render the actual flat net, mounted model and stud section. GLB units are SI metres."""

import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial import cKDTree
from skimage.measure import points_in_poly

from model import HERE, JIG, JIG_LIFT, MOUNT_PITCH, PARTS, Net, printable_mesh, solid, surface, warped

COL = dict(
    bone="#E3D2B2",
    root="#609692",
    proper="#25877D",
    accessory="#D5954E",
    plate="#C76656",
    membrane="#EAAF93",
    checkrein="#A77D50",
    dorsal="#798FB9",
    jig="#869D9E",
)
PAPER, BG, INK, MUTED, RULE = "#FAF9F5", "#F0F1EB", "#183633", "#516B68", "#CBD4CA"


def rgb(hexcol):
    return tuple(bytes.fromhex(hexcol[1:]))


def tint(mesh, key):
    mesh.visual.face_colors = [*rgb(COL[key]), 255]
    return mesh


def build_scene(out, job):
    bones = [tint(trimesh.load_mesh(out / "stl" / (name + ".stl")), "bone") for name in PARTS[:2]]
    dense = surface(job.reference.refine_to_length(MOUNT_PITCH))
    uv = dense.triangles_center[:, :2]
    colors = np.tile([*rgb(COL["root"]), 255], (len(uv), 1))
    for name in ("membrane", "dorsal", "proper", "accessory", "checkrein", "plate"):
        mask = np.zeros(len(uv), dtype=bool)
        for contour in job.tissues[name].to_polygons():
            mask ^= points_in_poly(uv, contour)
        colors[mask] = [*rgb(COL[name]), 255]
    for name, centre in job.anchors.items():
        local = (uv - centre) @ job.inverse[name].T
        colors[np.linalg.norm(local / [job.rx, job.ry], axis=1) < 1] = [*rgb(COL["root"]), 255]

    def pose(fn):
        mesh = trimesh.Trimesh(fn(dense.vertices), dense.faces, process=False)
        mesh.visual.face_colors = colors
        return mesh

    posed, flat = pose(job.mounted), pose(job.develop.flatten)
    installed = printable_mesh(warped(job.reference, job.mounted, MOUNT_PITCH))
    nearest = cKDTree(posed.triangles_center).query(installed.triangles_center)[1]
    installed.visual.face_colors = colors[nearest]
    scene = trimesh.Scene()
    for name, src in zip([*PARTS[:2], "03_tissue_net_mounted"], [*bones, installed]):
        mesh = src.copy()
        mesh.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))
        mesh.apply_scale(0.001)
        scene.add_geometry(mesh, node_name=name, geom_name=name)
    path = out / "assembly.glb"
    scene.export(path)
    loaded = trimesh.load_scene(path)
    if set(loaded.graph.nodes_geometry) != set(scene.graph.nodes_geometry):
        raise ValueError("Unexpected bodies in assembly GLB")
    for node in loaded.graph.nodes_geometry:
        transform, key = loaded.graph[node]
        mesh = loaded.geometry[key].copy()
        mesh.apply_transform(transform)
        mesh.apply_scale(1000)
        mesh.merge_vertices(merge_tex=True, merge_norm=True)
        if not mesh.is_volume or len(mesh.split(only_watertight=False)) != 1:
            raise ValueError(f"GLB body did not survive float32 export: {node}")
    return [*bones, installed], flat


def unit(v):
    return np.array(v) / np.linalg.norm(v)


def render(meshes, size, target, scale, view, roll=0, axis=(0, 0, 1)):
    # Back-to-front exterior triangles in orthographic projection; supersample the silhouette.
    w, h = size
    normal = unit(view)
    right = unit(np.array(axis) - np.dot(axis, normal) * normal)
    up = np.cross(normal, right)
    a = np.radians(roll)
    right, up = np.cos(a) * right - np.sin(a) * up, np.sin(a) * right + np.cos(a) * up
    light = unit(0.48 * normal - 0.32 * right + 0.78 * up)
    bounds = np.concatenate([m.vertices for m in meshes]) - np.asarray(target)
    axes = np.column_stack((right, up))
    projected = bounds @ axes
    lo, hi = projected.min(0), projected.max(0)
    centre = (lo + hi) / 2
    scale = min(scale, (w - 14) / (hi[0] - lo[0]), (h - 14) / (hi[1] - lo[1]))

    def project(p):
        v = np.asarray(p) - np.asarray(target)
        return np.stack(
            (w / 2 + (v @ right - centre[0]) * scale, h / 2 - (v @ up - centre[1]) * scale), axis=-1
        )

    polys, depths, fills = [], [], []
    for mesh in meshes:
        faces = mesh.faces
        p = project(mesh.vertices)[faces]
        valid = (mesh.face_normals @ normal > 0) & (p[:, :, 0].max(1) >= 0) & (p[:, :, 0].min(1) <= w)
        valid &= (p[:, :, 1].max(1) >= 0) & (p[:, :, 1].min(1) <= h)
        n = mesh.vertex_normals[faces[valid]].mean(1)
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-8)
        diffuse = 0.68 + 0.36 * np.maximum(n @ light, 0)
        spec = 10 * np.maximum(n @ unit(normal + light), 0) ** 14
        base = mesh.visual.face_colors[valid, :3].astype(float)
        fills.append(np.clip(base * diffuse[:, None] + spec[:, None], 0, 255).astype("B"))
        polys.append(np.round(p[valid] * 2).astype(int))
        depths.append(mesh.triangles_center[valid] @ normal)
    polys, fills, depths = np.concatenate(polys), np.concatenate(fills), np.concatenate(depths)
    img = Image.new("RGB", (w * 2, h * 2), BG)
    drawing = ImageDraw.Draw(img)
    for i in np.argsort(depths):
        drawing.polygon(polys[i].ravel().tolist(), fill=tuple(fills[i]))
    return img.resize(size, Image.Resampling.LANCZOS), project


def font(size, weight=3):
    for path in [
        f"/System/Library/Fonts/ヒラギノ角ゴシック W{weight}.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    ]:
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.truetype("DejaVuSans.ttf", size)


def stud_section(meshes, job, size):
    """True axial slice through the middle palmar button; crop to the eyelet."""
    uv = job.anchors["M_palm"]
    xy = job.env.project(uv[None, :], [0])[0, :2]
    w, h = size
    canvas = Image.new("RGBA", (2 * w, 2 * h), BG)
    for mesh, color in ((meshes[1], COL["bone"]), (meshes[2], COL["root"])):
        layer = Image.new("RGBA", canvas.size)
        d = ImageDraw.Draw(layer)
        polys = solid(mesh).slice(uv[1]).to_polygons()

        def area(p):
            return np.sum(p[:, 0] * np.roll(p[:, 1], -1) - p[:, 1] * np.roll(p[:, 0], -1))

        for poly in sorted(polys, key=lambda p: -abs(area(p))):
            p = (poly - xy) * 53.0 + [w * 0.50, h * 0.57]
            pts = [tuple(x) for x in np.round(2 * p).astype(int)]
            d.polygon(pts, fill=color if area(poly) > 0 else (0, 0, 0, 0))
            d.line([*pts, pts[0]], fill="#556963", width=2)
        canvas = Image.alpha_composite(canvas, layer)
    return canvas.convert("RGB").resize(size, Image.Resampling.LANCZOS)


def draw_preview(meshes, flat, out, job):
    page = Image.new("RGB", (1620, 1040), PAPER)
    d = ImageDraw.Draw(page)

    def text(x, y, t, sz, col=INK, weight=3):
        d.text((x, y), t, font=font(sz, weight), fill=col, anchor="lt")

    def panel(x, y, w, h, t):
        d.rounded_rectangle((x, y, x + w, y + h), radius=16, fill=BG)
        text(x + 22, y + 18, t, 24, weight=6)

    text(40, 26, "示指PIP関節　骨に直接留める組織模型", 42, weight=6)
    text(42, 85, "基節骨・中節骨と、一枚で取り付ける掌側板・靱帯・背側関節包", 22, MUTED)
    d.text((1578, 56), "OpenHands   /   1:1   /   TPU 90A", font=font(21, 6), fill=MUTED, anchor="rm")
    panel(36, 139, 817, 394, "平らに印刷するTPU")
    img, _ = render([flat], (775, 268), (0, 0, 0), 18, (0, 0, 1), 0, (1, 0, 0))
    page.paste(img, (58, 194))
    text(60, 476, "中央の赤が掌側板。左右の翼を骨面へ回し、青の関節包を手背へ送ります。", 17, MUTED)
    text(60, 505, "各端の丸い穴が留め頭を受け、浅い切り込みが骨面の丸みに沿って開閉します。", 16, MUTED)
    panel(873, 139, 711, 394, "組み上がり")
    img, _ = render(meshes, (673, 143), (0, 0, 15), 10.0, (-1, -0.28, 0.15), 3)
    page.paste(img, (891, 196))
    clipped = [
        tint(surface(solid(m).trim_by_plane((0, 0, 1), 8).trim_by_plane((0, 0, -1), -31)), "bone")
        for m in meshes[:2]
    ] + [meshes[2]]
    img, _ = render(clipped, (623, 140), (0, 0, 20), 11, (0.08, -1, 0.04), 0)
    page.paste(img, (919, 345))
    text(896, 495, "上は側面、下は掌側。基節骨が左、中節骨が右です。", 17, MUTED)
    panel(36, 552, 817, 329, "取り付けに使う仮の台")
    jig = tint(trimesh.load_mesh(out / "stl" / (JIG + ".stl")), "jig")
    jig.apply_translation((0, 0, -JIG_LIFT))
    jig.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    img, _ = render([jig, *meshes[:2]], (765, 206), (0, 0, 13), 11, (1, -0.67, 0.28), -2)
    page.paste(img, (61, 604))
    text(60, 830, "掌側を上に置き、中央を合わせて両翼を順に押さえます。取り付けたら台から外します。", 16, MUTED)
    panel(873, 552, 711, 329, "中節骨・掌側の留め頭の断面")
    img = stud_section(meshes, job, (663, 191))
    page.paste(img, (897, 611))
    text(898, 832, "骨と一体の傘状の頭が、浅い座に収まったTPUの穴縁に掛かります。", 16, MUTED)
    labels = [
        ("proper", "固有側副靱帯"),
        ("accessory", "副側副靱帯"),
        ("plate", "掌側板"),
        ("checkrein", "手綱靱帯"),
        ("membrane", "近位膜性部"),
        ("dorsal", "背側関節包"),
    ]
    for i, (key, label) in enumerate(labels):
        x = 42 + (i % 6) * 258
        y = 911
        d.rounded_rectangle((x, y, x + 14, y + 30), radius=4, fill=COL[key])
        text(x + 24, y, label, 17, weight=6)
        text(x + 25, y + 25, f"{job.cfg[key]:.2f} mm", 16, MUTED)
    d.line((42, 978, 1579, 978), fill=RULE, width=2)
    text(
        42,
        996,
        "Munyebvu ほか / OpenHands（CC BY-SA 4.0）　 色は組織の識別用。組立図は設計上の取り付け姿勢です。",
        16,
        MUTED,
    )
    page.save(out / "preview.png", optimize=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=HERE)
    ap.add_argument("--design", type=Path)
    args = ap.parse_args()
    job = Net(json.loads((args.design or args.out / "design.json").read_text()))
    meshes, flat = build_scene(args.out, job)
    draw_preview(meshes, flat, args.out, job)
