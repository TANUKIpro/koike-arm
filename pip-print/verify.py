"""Measure the released STL solids, the developed sheet, and the registered assembly."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import trimesh
from skimage.measure import points_in_poly

from model import CAL, HERE, JIG, JIG_LIFT, MOUNT_PITCH, PARTS, Net, oval, solid, warped


def inspect_meshes(out):
    parts, stats = {}, {}
    for folder, names in [("stl", [*PARTS, JIG]), ("calibration", CAL)]:
        if {p.stem for p in (out / folder).glob("*.stl")} != set(names):
            raise ValueError(f"Unexpected or missing printable parts in {folder}")
        for name in names:
            path = out / folder / f"{name}.stl"
            mesh = trimesh.load_mesh(path)
            body_count = len(mesh.split(only_watertight=False))
            if not mesh.is_volume or body_count != 1:
                raise ValueError(f"{name}: volume={mesh.is_volume}, components={body_count}")
            parts[name] = solid(mesh)
            stats[name] = dict(
                triangles=len(mesh.faces),
                closed_components=body_count,
                volume_mm3=round(mesh.volume, 3),
                size_mm=mesh.extents.round(3).tolist(),
                sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            )
    return parts, stats


def trace(part, net, uv, lower=-1.0, upper=3.4):
    line = net.mounted(np.array([[*uv, lower], [*uv, upper]]))
    return [np.array(h.position) for h in part.ray_cast(*line)]


def flat_wall(part, net, uv):
    x, y, _ = net.develop.flatten(np.array([[*uv, 0.0]]))[0]
    hits = part.ray_cast((x, y, -0.5), (x, y, 3.2))
    return [h.position[2] for h in hits]


def inside(part, net, uv, h):
    line = net.mounted(np.array([[*uv, h], [*uv, 4.7]]))
    hits = part.ray_cast(*line)
    return bool(hits and np.dot(hits[0].normal, line[1] - line[0]) > 0)


def boundary(test, lo, hi):
    initial = test(lo)
    if test(hi) == initial:
        raise ValueError("Eyelet or fastener boundary missing")
    for _ in range(12):
        mid = (lo + hi) / 2
        if test(mid) == initial:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


def rim_width(loops, centre):
    """Shortest in-plane ligament of material from this eyelet to a free edge, including darts."""
    containing = [i for i, p in enumerate(loops) if points_in_poly(centre[None, :], p)[0]]
    if len(containing) != 2:
        raise ValueError("Aperture not enclosed by a single outside outline")
    eye = min(containing, key=lambda i: np.ptp(loops[i], axis=0).max())

    def distance(points, contour):
        start = contour
        delta = np.roll(start, -1, axis=0) - start
        offset = points[:, None, :] - start[None, :, :]
        t = np.clip(np.sum(offset * delta, axis=2) / np.maximum(np.sum(delta * delta, axis=1), 1e-14), 0, 1)
        return np.linalg.norm(offset - t[:, :, None] * delta, axis=2).min()

    return float(
        min(min(distance(loops[eye], p), distance(p, loops[eye])) for i, p in enumerate(loops) if i != eye)
    )


def anchors(parts, net, net3):
    cfg = net.cfg
    sheet = parts[PARTS[2]]
    results = {}
    contours = sheet.slice(0.55).to_polygons()
    for name, uv in net.anchors.items():
        bone = parts[PARTS[0 if name.startswith("P") else 1]]
        if flat_wall(sheet, net, uv) or trace(net3, net, uv):
            raise ValueError(f"{name}: blocked eyelet")
        gaps, plays, catches, neck_clear, centred, skin = [], [], [], [], [], []
        for angle in np.arange(12) * np.pi / 6:
            direction = np.array([np.cos(angle), np.sin(angle)])
            at = lambda t: net.site(name, t * direction)
            radius = lambda axes: 1 / np.linalg.norm(direction / axes)
            hole = boundary(lambda t: bool(flat_wall(sheet, net, at(t))), 0.60, 1.70)
            wrapped_hole = boundary(lambda t: inside(net3, net, at(t), 0.53), 0.60, 1.70)
            stem = boundary(lambda t: inside(bone, net, at(t), 0.52), 0.55, 1.60)
            head = boundary(
                lambda t: inside(bone, net, at(t), cfg["root"] + cfg["shoulder_play"] + 0.10), 0.65, 2.16
            )
            # Compare along the same developed-material direction as the flat printed aperture.
            flat = net.develop.flatten(np.array([[*(at(t)), 0] for t in (stem, hole, head)]))
            catches.append(np.linalg.norm(flat[2] - flat[1]) * np.sign(head - hole))
            neck_clear.append(np.linalg.norm(flat[1] - flat[0]) * np.sign(hole - stem))
            centred.append(abs(wrapped_hole - hole))
            sample = at((hole + head) / 2)
            rigid = trace(bone, net, sample)
            flexible = trace(net3, net, sample)
            if len(rigid) != 3 or len(flexible) != 2:
                raise ValueError(f"{name}: missing floor, lip or seated eyelet at {angle:.2f}")
            ray = rigid[-1] - rigid[0]
            ray /= np.linalg.norm(ray)
            gaps.append(np.dot(flexible[0] - rigid[0], ray))
            plays.append(np.dot(rigid[1] - flexible[-1], ray))
            # The outer fan also has to reach the seat; check further out wherever a petal exists.
            edge = at(0.88 * radius(np.array([net.rx, net.ry])))
            edge_tpu = trace(net3, net, edge)
            edge_bone = trace(bone, net, edge)
            if len(edge_tpu) == 2 and len(edge_bone) == 1:
                skin.append(np.linalg.norm(edge_tpu[0] - edge_bone[0]))
        if (
            min(catches) < 0.18
            or min(neck_clear) < 0.015
            or max(centred) > 0.07
            or min(gaps) < -0.025
            or max(gaps) > 0.30
            or min(plays) < -0.025
            or max(plays) > 0.26
            or len(skin) < 6
            or max(skin) > 0.30
        ):
            raise ValueError(
                f"{name}: overhang {min(catches):.3f}, neck {min(neck_clear):.3f}, "
                f"floor {np.round(gaps, 2)}, shoulder {np.round(plays, 2)}, "
                f"outer seat {np.round(skin, 2)}, registration {max(centred):.3f}"
            )
        for sign in (-1, 1):
            end = -1 if name.startswith("P") else 1
            if flat_wall(sheet, net, net.site(name, [sign * 1.92, end * 1.95])):
                raise ValueError(f"{name}: closed relief slit")
        job_ring = net.reference ^ net.footprint(name, oval(0, 0, 2.02, 1.82)).extrude(cfg["root"] + 0.1)
        ring = warped(job_ring, net.mounted)
        line = net.mounted(np.array([[*uv, 0], [*uv, 1]]))
        radial = line[1] - line[0]
        radial /= np.linalg.norm(radial)
        tangential = np.array([-radial[1], radial[0], 0])
        pulls = [
            radial,
            radial + 0.27 * tangential,
            radial - 0.27 * tangential,
            radial + [0, 0, 0.27],
            radial - [0, 0, 0.27],
        ]
        stops = [(ring.translate(0.45 * d / np.linalg.norm(d)) ^ bone).volume() for d in pulls]
        if min(stops) < 0.10:
            raise ValueError(f"{name}: insufficient lip engagement under a straight or oblique lift")
        flat_centre = net.develop.flatten(np.array([[*uv, 0]]))[0, :2]
        web = rim_width(contours, flat_centre)
        if web < 0.80:
            raise ValueError(f"{name}: only {web:.3f} mm of TPU between eyelet and a free edge")
        results[name] = dict(
            angles_measured=12,
            min_printed_eyelet_web_design_mm=round(web, 3),
            min_lift_stop_interference_at_0p45_mm_mm3=round(min(stops), 3),
            flat_hole_centre_mm=flat_centre.round(3).tolist(),
            min_head_overlap_on_developed_sheet_mm=round(min(catches), 3),
            min_neck_clearance_on_developed_sheet_mm=round(min(neck_clear), 3),
            floor_gap_mm=np.round([min(gaps + skin), max(gaps + skin)], 3).tolist(),
            underside_head_clearance_mm=np.round([min(plays), max(plays)], 3).tolist(),
            max_flat_vs_wrapped_bore_error_chart_mm=round(max(centred), 4),
        )
    return results


def paired_coupons(parts, job):
    result = {}
    for prefix, bone_part, tpu_part in (("P", CAL[0], CAL[1]), ("M", CAL[2], CAL[3])):
        a, b = [job.anchors[prefix + "_" + key] for key in ("right", "back")]
        for label, centre in zip(("right", "back"), (a, b)):
            x, y, z = job.mounted(np.array([[*centre, 3.0]]))[0]
            target = job.mounted(np.array([[*centre, -1.0]]))[0]
            if len(parts[bone_part].ray_cast((x, y, z), target)) != 1 or flat_wall(
                parts[tpu_part], job, centre
            ):
                raise ValueError("Missing stud or blocked opening on paired coupon")
            for d in ((1.65, 0), (-1.65, 0), (0, 1.55), (0, -1.55)):
                if len(flat_wall(parts[tpu_part], job, job.site(prefix + "_" + label, d))) != 2:
                    raise ValueError("Incomplete coupon eyelet")
        uv = np.linspace(a, b, 65)
        pts = np.column_stack((uv, np.full(len(uv), 0.55)))
        length = lambda v: float(np.linalg.norm(np.diff(v, axis=0), axis=1).sum())
        flat, mounted = [length(fn(pts)) for fn in (job.develop.flatten, job.mounted)]
        if abs(mounted / flat - 1) > 0.07:
            raise ValueError(f"{prefix}: excessive two-root mismatch")
        result[prefix] = dict(
            adjacent_eyelets=2,
            developed_path_mm=round(flat, 3),
            mounted_path_mm=round(mounted, 3),
            change_percent=round((mounted / flat - 1) * 100, 2),
        )
    return result


def material_edge_ratios(job):
    # Sample actual printed tissue only. The development solver also includes virtual cells in holes.
    xx, yy = np.meshgrid(job.develop.x, job.develop.y)
    grid = np.column_stack((xx.ravel(), yy.ravel()))
    loops = job.outline.to_polygons()

    def contains(points):
        mask = np.zeros(len(points), dtype=bool)
        for polygon in loops:
            mask ^= points_in_poly(points, polygon)
        return mask

    grid = grid[contains(grid)]
    ratios = []
    for delta in np.array([[1, 0], [0, 1], [1, 1], [-1, 1]]) * 0.17:
        a, b = grid - delta, grid + delta
        keep = contains(a) & contains(b)

        def positions(uv):
            return np.column_stack((uv[keep], np.full(np.count_nonzero(keep), 0.55)))

        p, q = positions(a), positions(b)
        lengths = [np.linalg.norm(fn(p) - fn(q), axis=1) for fn in (job.mounted, job.develop.flatten)]
        ratios.extend(lengths[0] / lengths[1])
    return {
        k: round(float(v), 4)
        for k, v in zip(("min", "p05", "median", "p95", "max"), np.percentile(ratios, [0, 5, 50, 95, 100]))
    }


def check(out, cfg, job=None):
    parts, stats = inspect_meshes(out)
    job = job or Net(cfg)
    wrapped = warped(job.reference, job.mounted, MOUNT_PITCH)
    sheet = parts[PARTS[2]]
    if (
        abs(sheet.bounding_box()[2]) > 0.002
        or abs(sheet.bounding_box()[5] - max(cfg[k] for k in job.tissues)) > 0.012
    ):
        raise ValueError("TPU sheet not bed-flat at full design thickness")
    if len(sheet.slice(0.23).decompose()) != 1:
        raise ValueError("The first printed layers are not one continuous net")
    fx = anchors(parts, job, wrapped)
    pairs = paired_coupons(parts, job)
    wall_at = dict(
        membrane=(0, 16.0),
        checkrein=(29, 16.1),
        plate=(0, 21.4),
        accessory=(46, 21.2),
        proper=(97, 20.6),
        dorsal=(180, 20.0),
    )
    measured = {}
    for key, (theta, z) in wall_at.items():
        h = flat_wall(sheet, job, [job.env.arc_at(theta, z), z])
        if len(h) != 2 or abs(h[1] - h[0] - cfg[key]) > 0.022:
            raise ValueError(f"{key}: expected {cfg[key]} mm, found {h}")
        measured[key] = round(h[1] - h[0], 3)
    pp, mp = (parts[n] for n in PARTS[:2])
    overlaps = [max(0, (b ^ wrapped).volume()) for b in (pp, mp)]
    if max(overlaps) > 0.004:
        raise ValueError(f"Wrapped net intersects a bone: {overlaps} mm3")
    pivot = np.array([0.29, -0.35, 18.0])
    gaps = [pp.min_gap(mp.translate(-pivot).rotate((a, 0, 0)).translate(pivot), 5) for a in range(31)]
    if min(gaps) < 0.20:
        raise ValueError("Rigid flexion sweep found a collision")
    jig = parts[JIG]
    fixture_gaps = []
    for part in (pp, mp, wrapped):
        posed = part.rotate((-90, 0, 0)).translate((0, 0, JIG_LIFT))
        fixture_gaps.append(jig.min_gap(posed, 15))
        for lift in np.arange(0, 11, 0.5):
            if (jig ^ posed.translate((0, 0, lift))).volume() > 0.001:
                raise ValueError("Cradle catches a part on removal")
    if min(fixture_gaps) < 0.04 or max(fixture_gaps[:2]) > 0.65 or fixture_gaps[2] < 2:
        raise ValueError(f"Cradle seat and central window: {fixture_gaps}")
    return dict(
        units="mm",
        meshes=stats,
        assembly_parts=PARTS,
        temporary_tool=JIG,
        integral_studs=len(fx),
        attachment_measurements=fx,
        paired_fit=pairs,
        flat_tissue_thickness_mm=measured,
        development_grid_edge_ratio=job.develop.strain,
        printed_mid_surface_sampled_edge_ratio=material_edge_ratios(job),
        nominal_bone_sheet_intersection_mm3=np.round(overlaps, 5).tolist(),
        opposing_bones_min_gap_0_to_30_deg_at_1_deg_mm=round(min(gaps), 3),
        fixture_min_gaps_bones_then_sheet_mm=np.round(fixture_gaps, 3).tolist(),
        physical_test="Pending. Installed shape is a geometric registration, not a TPU deformation or fatigue test.",
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=HERE)
    ap.add_argument("--design", type=Path)
    args = ap.parse_args()
    cfg = json.loads((args.design or args.out / "design.json").read_text())
    report = check(args.out, cfg)
    (args.out / "verification.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
    print(f"Validated {len(report['meshes'])} solids and {report['integral_studs']} integral attachments.")
