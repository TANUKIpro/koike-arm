"""Make four independently editable, single-material 3MF plates and optionally test-slice them."""

import argparse
import io
import hashlib
import json
import re
import subprocess
import tempfile
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import numpy as np
import trimesh

from model import CAL, HERE, JIG, PARTS


APP = Path("/Applications/BambuStudio.app/Contents")
PLA, TPU = "Bambu PLA Basic", "Bambu TPU 90A"
LAYOUT = {
    "01_bones_PLA": (PLA, [(PARTS[0], 104, 128, 90), (PARTS[1], 132, 128, 90), (JIG, 162, 128, 0)]),
    "02_tissues_TPU90A": (TPU, [(PARTS[2], 128, 128, 0)]),
    "03_fit_PLA": (PLA, [(CAL[0], 111, 128, 0), (CAL[2], 142, 128, 0)]),
    "04_fit_TPU90A": (TPU, [(CAL[1], 109, 114, 0), (CAL[3], 141, 114, 0), (CAL[4], 128, 147, 0)]),
}
CORE = "{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}"
LICENSE = "CC BY-SA 4.0 — OpenHands, T. A. Munyebvu et al., 2024; adapted index PIP teaching model."


def profile(folder, name):
    # Bambu distributes individual profiles with inherited defaults and template fragments.
    full = json.loads((folder / (name + ".json")).read_text())
    data = profile(folder, full["inherits"]) if "inherits" in full else {}
    for snippet in full.get("include", []):
        data.update(profile(folder, snippet))
    omit = {
        "include",
        "inherits",
        "from",
        "instantiation",
        "name",
        "type",
        "setting_id",
        "compatible_printers",
        "description",
        "filament_id",
    }
    data.update({k: v for k, v in full.items() if k not in omit})
    return data


def settings(material, profiles):
    machine = "Bambu Lab X2D 0.4 nozzle"
    process = "0.16mm High Quality @BBL X2D"
    filament = material + " @BBL X2D 0.4 nozzle"
    s = {
        **profile(profiles / "machine", machine),
        **profile(profiles / "process", process),
        **profile(profiles / "filament", filament),
    }
    s.update(
        name="project_settings",
        version="02.09.01.70",
        printer_settings_id=machine,
        print_settings_id=process,
        filament_settings_id=[filament],
        filament_colour=["#65AAA3" if material == TPU else "#DFD2B8"],
        filament_ids=["GFU03" if material == TPU else "GFA00"],
        curr_bed_type="Textured PEI Plate",
        wall_generator="arachne",
        wall_loops="3",
        enable_support="1",
        support_type="normal(auto)",
        support_on_build_plate_only="1",
        support_filament="0",
        support_interface_filament="0",
        support_top_z_distance="0.32" if material == TPU else "0.16",
        support_object_xy_distance="0.45",
        support_threshold_angle="35",
        sparse_infill_density="25%" if material == TPU else "18%",
        brim_type="outer_only",
        brim_width="3",
        enable_prime_tower="0",
    )
    if material == TPU:
        # Flat, open eyelets; concentric perimeters follow the curved and branching bands.
        s.update(
            enable_support="0",
            brim_type="no_brim",
            top_shell_layers="32",
            bottom_shell_layers="32",
            top_surface_pattern="concentric",
            bottom_surface_pattern="concentric",
            internal_solid_infill_pattern="concentric",
        )
    s["from"] = "project"
    return s


def write_plate(path, rows, out, project):
    scene = trimesh.Scene()
    for i, (name, x, y, angle) in enumerate(rows):
        folder = "calibration" if name in CAL else "stl"
        mesh = trimesh.load_mesh(out / folder / (name + ".stl"))
        T = trimesh.transformations.rotation_matrix(np.radians(angle), [1, 0, 0])
        mesh.apply_transform(T)
        lo, hi = mesh.bounds
        shift = [x - (lo[0] + hi[0]) / 2, y - (lo[1] + hi[1]) / 2, -lo[2]]
        matrix = trimesh.transformations.translation_matrix(shift)
        key = f"{i + 1:02d}_{name}"
        scene.add_geometry(mesh, node_name=key, geom_name=key, transform=matrix)
    # Contents are millimetres and all mesh items are separate movable objects.
    with (
        zipfile.ZipFile(io.BytesIO(scene.export(file_type="3mf"))) as src,
        zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as dest,
    ):
        for entry in src.namelist():
            content = src.read(entry)
            if entry == "3D/3dmodel.model":
                root = ET.fromstring(content)
                for name, val in [
                    ("Application", "BambuStudio-02.09.01.70"),
                    ("BambuStudio:3mfVersion", "1"),
                    ("Title", path.stem),
                    ("License", LICENSE),
                    ("Description", "1:1 mm. https://github.com/abel-research/OpenHands"),
                ]:
                    tag = ET.Element(CORE + "metadata", name=name)
                    tag.text = val
                    root.insert(0, tag)
                ET.register_namespace("", CORE[1:-1])
                content = ET.tostring(root, encoding="utf-8", xml_declaration=True)
                objects = root.findall(f"{CORE}resources/{CORE}object")
            dest.writestr(entry, content)
        # Specify the plate explicitly; the slicer otherwise imports neutral 3MFs as a loose model.
        config = ET.Element("config")
        plate = ET.SubElement(config, "plate")
        ET.SubElement(plate, "metadata", key="plater_id", value="1")
        for obj in objects:
            id_ = obj.get("id")
            o = ET.SubElement(config, "object", id=id_)
            ET.SubElement(o, "metadata", key="name", value=obj.get("name", "PIP"))
            ET.SubElement(o, "metadata", key="extruder", value="1")
            inst = ET.SubElement(plate, "model_instance")
            for k, v in [("object_id", id_), ("instance_id", "0"), ("identify_id", id_)]:
                ET.SubElement(inst, "metadata", key=k, value=v)
        dest.writestr("Metadata/model_settings.config", ET.tostring(config, encoding="utf-8"))
        dest.writestr("Metadata/project_settings.config", json.dumps(project))


def flat_paths(gcode, path, row):
    """Rasterise the nominal Bambu extrusion beads and compare openings to the exported STL."""
    from PIL import Image, ImageDraw
    from scipy import ndimage
    from model import solid

    name, x, y, _ = row
    mesh = trimesh.load_mesh(path.parent.parent / "stl" / (name + ".stl"))
    low, high = mesh.bounds[:, :2]
    shift = np.array([x, y]) - (low + high) / 2
    pitch = 0.05
    origin = low + shift - 1
    size = tuple(np.ceil((high - low + 2) / pitch).astype(int))
    pixel = lambda xy: tuple(np.round((np.asarray(xy) - origin) / pitch).astype(int))
    samples = []
    for poly in solid(mesh).slice(0.2).to_polygons():
        area = np.sum(poly[:, 0] * np.roll(poly[:, 1], -1) - poly[:, 1] * np.roll(poly[:, 0], -1))
        if area < -0.20:  # signed double area; omit sub-nozzle Boolean seams
            image = Image.new("L", size)
            ImageDraw.Draw(image).polygon([pixel(v + shift) for v in poly], fill=1)
            dist = ndimage.distance_transform_edt(np.asarray(image))
            samples.append(np.unravel_index(dist.argmax(), dist.shape))
    if len(samples) != 11:
        raise ValueError(f"Expected eight eyelets and three tissue windows, got {len(samples)}")
    layers = []
    fields = re.compile(r"([XYE])(-?[\d.]+)")
    for block in gcode.split("; CHANGE_LAYER")[1:]:
        height = float(re.search(r"; Z_HEIGHT: ([\d.]+)", block)[1])
        if height > 0.84 + 0.001:
            break
        canvas = Image.new("L", size)
        draw = ImageDraw.Draw(canvas)
        at = None
        width = 0.42
        feature = ""
        for line in block.splitlines():
            if line.startswith("; FEATURE: "):
                feature = line[11:].strip()
            elif line.startswith("; LINE_WIDTH: "):
                width = float(line.split()[-1])
            elif line.startswith(("G0 ", "G1 ", "G2 ", "G3 ")):
                token = {k: float(v) for k, v in fields.findall(line.split(";", 1)[0])}
                if not ("X" in token or "Y" in token):
                    continue
                pos = (token.get("X", at[0] if at else 0), token.get("Y", at[1] if at else 0))
                if (
                    at
                    and token.get("E", 0) > 0
                    and feature
                    in (
                        "Inner wall",
                        "Outer wall",
                        "Bottom surface",
                        "Top surface",
                        "Gap infill",
                        "Internal solid infill",
                    )
                ):
                    if line.startswith(("G2 ", "G3 ")):
                        raise ValueError("Curved extrusion requires arc sampling")
                    draw.line([pixel(at), pixel(pos)], fill=1, width=max(1, round(width / pitch)))
                at = pos
        mask = np.asarray(canvas, dtype=bool)
        material, count = ndimage.label(mask, np.ones((3, 3)))
        significant = int(np.count_nonzero(np.bincount(material.ravel())[1:] * pitch**2 > 0.15))
        voids, _ = ndimage.label(~mask)
        ids = [voids[p] for p in samples]
        if significant != 1 or 0 in ids or voids[0, 0] in ids or len(set(ids)) != len(samples):
            raise ValueError(f"G-code topology at {height} mm: {significant} bodies, openings {ids}")
        clearance = ndimage.distance_transform_edt(~mask)
        layers.append(
            dict(
                z_mm=height,
                connected_tissue=significant,
                through_openings=len(ids),
                min_free_radius_at_probes_mm=round(min(clearance[p] for p in samples) * pitch, 3),
            )
        )
    if len(layers) < 4:
        raise ValueError("Expected multiple common layers of the TPU net")
    return layers


def slice_plate(path, rows, binary):
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        result = subprocess.run(
            [
                str(binary),
                "--debug",
                "2",
                "--orient",
                "0",
                "--arrange",
                "0",
                "--slice",
                "0",
                "--outputdir",
                tmp,
                str(path),
            ],
            capture_output=True,
            text=True,
            cwd=work,
        )
        sliced = work / "plate_1.gcode"
        if result.returncode or not sliced.exists():
            raise RuntimeError(
                f"{path.name} slice failed ({result.returncode})\n{(result.stdout + result.stderr)[-3500:]}"
            )
        gcode = sliced.read_text()
        info = json.loads((work / "result.json").read_text())
        plate = info["sliced_plates"][0]
        names = [obj["name"] for obj in plate["objects"]]
        printed = set(re.findall(r"^; start printing object, unique label id: (\d+)", gcode, re.M))
        # Studio omits object-label comments on a single-object plate.
        labels_ok = len(printed) == len(rows) or (len(rows) == 1 and not printed)
        feature_moves = gcode.split("; FEATURE: Outer wall", 1)
        if (
            not labels_ok
            or len(names) != len(rows)
            or len(feature_moves) != 2
            or not re.search(r"^G1 X.* E[.0-9]", feature_moves[1], re.M)
        ):
            raise ValueError(f"{path.name}: expected {len(rows)} objects with toolpaths, got {printed}")
        loaded = dict(re.findall(r"^; (\w+) = (.*)$", gcode, re.M))
        layers = int(re.search(r"total layer number:\s*(\d+)", gcode).group(1))
        with zipfile.ZipFile(path) as src:
            requested = json.loads(src.read("Metadata/project_settings.config"))
        if (
            loaded["filament_settings_id"].strip('"') != requested["filament_settings_id"][0]
            or loaded["printer_settings_id"] != requested["printer_settings_id"]
            or abs(info["layer_height"] - 0.16) > 0.001
            or info["return_code"] != 0
            or plate["warning_message"]
        ):
            raise ValueError(f"Slicer profile or warning: {plate['warning_message']}")
        features = plate["feature_type_times"]
        if "TPU" in path.stem and (
            layers > int(loaded["top_shell_layers"]) or features.get("Sparse infill", 0) > 0
        ):
            raise ValueError("TPU tissues should be solid throughout.")
        if "TPU" in path.stem and (
            features.get("Support", 0)
            or loaded["brim_type"] != "no_brim"
            or loaded["bottom_surface_pattern"] != "concentric"
        ):
            raise ValueError("Flat TPU plate must retain open holes and contour-following paths")
        report = dict(
            objects=len(names),
            layers=layers,
            printer=loaded["printer_settings_id"],
            filament=loaded["filament_settings_id"].strip('"'),
            layer_mm=round(info["layer_height"], 3),
            object_names=names,
            supports=features.get("Support", 0) > 0,
            slicer=next(l for l in gcode.splitlines() if l.startswith("; BambuStudio"))[2:],
            estimated_g=round(plate["filaments"][0]["total_used_g"], 2),
            plate_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            plate_warnings=plate["warning_message"],
        )
        if rows[0][0] == PARTS[2]:
            report["flat_net_bead_check"] = flat_paths(gcode, path, rows[0])
        return report


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=HERE)
    ap.add_argument("--profiles", type=Path, default=APP / "Resources/profiles/BBL")
    ap.add_argument("--slicer", type=Path, default=APP / "MacOS/BambuStudio")
    ap.add_argument("--slice", action="store_true")
    args = ap.parse_args()
    folder = args.out / "plates"
    folder.mkdir(exist_ok=True)
    reports = {}
    for name, (material, rows) in LAYOUT.items():
        path = folder / (name + ".3mf")
        s = settings(material, args.profiles)
        write_plate(path, rows, args.out, s)
        if args.slice:
            reports[name] = slice_plate(path.resolve(), rows, args.slicer)
        print(name, flush=True)
    if args.slice:
        (args.out / "slicing.json").write_text(json.dumps(reports, indent=2) + "\n")
