"""Build a new fit trial from a physical observation and verify the exported parts before saving it."""

import argparse
import json
import tempfile
from pathlib import Path

from model import HERE, generate
from plates import APP, LAYOUT, settings, slice_plate, write_plate
from preview import build_scene, draw_preview
from verify import check


ADJUST = {
    "button-tight": ("head_overhang", -0.06),
    "button-loose": ("head_overhang", 0.06),
    "seat-tight": ("seat_clearance", 0.05),
    "root-lifts": ("shoulder_play", -0.025),
}


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True, help="New trial directory.")
    ap.add_argument("--design", type=Path, default=HERE / "design.json")
    ap.add_argument("--observed", choices=["as-designed", *ADJUST], default="as-designed")
    ap.add_argument("--note", default="", help="Material, result of a physical test, or literature reference.")
    ap.add_argument("--profiles", type=Path, default=APP / "Resources/profiles/BBL")
    ap.add_argument("--slicer", type=Path, default=APP / "MacOS/BambuStudio")
    args = ap.parse_args()
    if args.out.exists():
        ap.error("Use a new directory for the next trial.")
    original = json.loads(args.design.read_text())
    change = {}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.out.parent) as temp:
        stage = Path(temp) / "candidate"
        attempts = []
        for fraction in (1, 0.5, 0.25) if args.observed in ADJUST else (1,):
            cfg = original.copy()
            if args.observed in ADJUST:
                key, step = ADJUST[args.observed]
                cfg[key] = round(original[key] + fraction * step, 4)
                change = {key: {"from": original[key], "to": cfg[key]}}
            try:
                job = generate(stage, cfg)
                geometry = check(stage, cfg, job)
            except ValueError as exc:
                attempts.append({"change_mm": change, "rejected": str(exc)})
                continue
            break
        else:
            raise SystemExit(f"No candidate passed geometry verification: {attempts}")
        meshes, flat = build_scene(stage, job)
        draw_preview(meshes, flat, stage, job)
        plate_dir = stage / "plates"
        plate_dir.mkdir()
        slices = {}
        for name, (material, rows) in LAYOUT.items():
            plate = plate_dir / f"{name}.3mf"
            write_plate(plate, rows, stage, settings(material, args.profiles))
            slices[name] = slice_plate(plate.resolve(), rows, args.slicer)
        records = {
            "design": cfg,
            "verification": geometry,
            "slicing": slices,
            "revision": {
                "input_design": args.design.name,
                "observed": args.observed,
                "note": args.note,
                "change_mm": change,
                "rejected_attempts": attempts,
            },
        }
        for name, value in records.items():
            (stage / f"{name}.json").write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n")
        stage.rename(args.out)
    print(f"Validated trial: {args.out}")
