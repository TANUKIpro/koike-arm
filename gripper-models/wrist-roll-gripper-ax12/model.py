"""CRANE+ V2 用の手首ロールと開閉爪。長さは mm、角度は deg。"""

import argparse
from importlib import import_module
from itertools import combinations
from pathlib import Path
import sys

import cadquery as cq

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

jaw = import_module("so101-gripper-ax12.gripper")
mount = import_module("solarian-gripper1-ax12.gripper")
ORIGIN = (0, 0, 0)
X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)

# 原点は手首サーボ前フランジの軸中心。+Y が指先方向、ホーンの座面は Y = 5。
WEB_T = 5.0
WEB_FRONT = mount.HORN_Y + WEB_T
SCREW_LENGTH = 6.0
SEAT_T = 2.6  # M2×6 の首下をホーンとケースの両方に合わせる
HEAD_RECESS = WEB_T - SEAT_T
CASE_GAP = 0.8  # 結合板とグリッパーサーボ側面との隙間
PIVOT_Y = WEB_FRONT + CASE_GAP + jaw.FLANGE_Y
HAND_OFFSET = (-jaw.GRIP_X, PIVOT_Y, 0)  # 閉じた把持面の中心線をロール軸に合わせる
EAR_IN = jaw.FLANGE_Z + jaw.FIT
EAR_T = 3.8
EAR_OUT = EAR_IN + EAR_T
EAR_RECESS = EAR_T - SEAT_T
EAR_MARGIN = 3.25
CASE_X = (jaw.FLANGE_HOLES_X[0], jaw.FLANGE_HOLES_X[-1])
REAR_HOLES = [(x, -jaw.FLANGE_HOLE_Y) for x in CASE_X]
R = jaw.HORN_HOLE_R
HORN_HOLES = [(R, 0), (0, R), (-R, 0), (0, -R)]
ROLL_LIMIT = 90
OPEN_LIMIT = 90
PAD_FIT = 0.25  # TPU 用アリ溝の入口・底の片側あたりの増し幅と、深さの増分 [mm]
# link4 の残存ブラケットから測った値。アダプターの穴とは独立した基準にする。
BRACKET_HOLES = [(-8.0, -36.0), (8.0, -36.0)]
BRACKET_SEATS = (-25.6, 9.6)  # 下・上の純正ねじの頭が座る Z
NUT_COVER = 2.0  # 差し込み部の端面からナットまでの樹脂厚


def arm_adapter():
    """純正ブラケットのリブの間に、ねじを受ける四つの座を残す。"""
    adapter = mount.arm_adapter()
    rear = mount.ADAPTER_Y[0]
    low, high = mount.TONGUE_Z
    floor = rear + 3.4
    relief = mount.box((-12.8, 12.8), (rear, floor), (low, high))
    for x, hole_y in BRACKET_HOLES:
        for z, inward in ((low, 1), (high, -1)):
            # 耳の根元の斜面を避け、ナットの周囲は奥まで肉を残す。
            profile = [(rear + 1.3, z), (floor, z), (floor, z + inward * 4.3),
                       (rear + 0.3, z + inward * 4.3), (rear + 0.3, z + inward)]
            lug = cq.Workplane("YZ", origin=(x - 3.1, 0, 0)).polyline(profile).close().extrude(6.2)
            relief = relief.cut(lug)
            # 二面幅 4 mm の六角ナットは、ねじ中心から奥の頂点まで 2.31 mm。
            nut_z = z + inward * NUT_COVER
            slot_z = sorted((nut_z, nut_z + inward * mount.M2NUT_T))
            slot_x = (x - mount.M2NUT_W / 2, x + mount.M2NUT_W / 2)
            adapter = adapter.cut(mount.box(slot_x, (rear, hole_y + 2.5), slot_z))
    return adapter.cut(relief).val()


def roll_carrier():
    """ホーン座と、グリッパーサーボの後列フランジを挟む二枚の耳を一体にする。"""
    x0 = CASE_X[0] - jaw.GRIP_X - EAR_MARGIN
    x1 = CASE_X[1] - jaw.GRIP_X + EAR_MARGIN
    hole_y = PIVOT_Y - jaw.FLANGE_HOLE_Y
    face = mount.xz(WEB_FRONT)
    web = (face.moveTo(x0, -EAR_OUT).lineTo(x1, -EAR_OUT).lineTo(x1, EAR_OUT)
           .lineTo(x0, EAR_OUT).lineTo(-6, 11).threePointArc((-12.5, 0), (-6, -11))
           .close().extrude(WEB_T).edges("|Y").fillet(1.4))
    web = web.cut(face.center(x1 - 8, 0).slot2D(23, 8, 90).extrude(WEB_T))
    web = web.cut(face.circle(3.5).extrude(WEB_T))  # ホーン中央の固定ねじの逃げ
    web = web.cut(face.pushPoints(HORN_HOLES).circle(jaw.M2_HOLE / 2).extrude(WEB_T))
    web = web.cut(face.pushPoints(HORN_HOLES).circle(mount.M2_HEAD / 2).extrude(HEAD_RECESS))

    for z0 in (-EAR_OUT, EAR_IN):
        ear = jaw.box((x0, x1), (WEB_FRONT - 1.5, hole_y + EAR_MARGIN), (z0, z0 + EAR_T))
        web = web.union(ear.edges("|Z").fillet(1.2))
    pts = [(x - jaw.GRIP_X, hole_y) for x in CASE_X]
    holes = cq.Workplane("XY").workplane(offset=-EAR_OUT).pushPoints(pts)
    web = web.cut(holes.circle(jaw.M2_HOLE / 2).extrude(2 * EAR_OUT))
    for side in (-1, 1):
        outer = cq.Workplane("XY").workplane(offset=side * EAR_OUT).pushPoints(pts)
        web = web.cut(outer.circle(mount.M2_HEAD / 2).extrude(-side * EAR_RECESS))
    return web.val()


def compound(shapes):
    return cq.Compound.makeCompound(list(shapes))


def bracket_fasteners():
    """元の取付穴に戻す M2×6 なべねじと M2 ナット。ねじ山と十字穴は省略。"""
    screws, nuts = [], []
    for seat, face, inward in zip(BRACKET_SEATS, mount.TONGUE_Z, (1, -1)):
        plane = cq.Workplane("XY").workplane(offset=seat).pushPoints(BRACKET_HOLES)
        shanks = plane.circle(1).extrude(inward * SCREW_LENGTH)
        heads = plane.circle(1.75).extrude(-inward * 1.4)
        screws.extend(shanks.union(heads).solids().vals())
        nut_z = face + inward * NUT_COVER
        for x, y in BRACKET_HOLES:
            nut = cq.Workplane("XY", origin=(x, y, nut_z))
            nuts.append(nut.polygon(6, 4, circumscribed=True).circle(1).extrude(inward * 1.6).val())
        assert SCREW_LENGTH > abs(nut_z - seat) + mount.M2NUT_T, "M2×6 がナットを貫通しません"
    return compound(screws), compound(nuts)


def ax12():
    """メーカー STEP をケースと出力ホーン（中央ねじを含む）に分ける。"""
    solids = cq.importers.importStep(str(HERE / "reference/AX-12A.step")).val().Solids()
    case, horn = [], []
    for solid in solids:
        # ホーン座面に届くのはホーンとその中央ねじだけ。元の軸は +Z。
        (horn if solid.BoundingBox().zmax >= jaw.HORN_Z - 0.01 else case).append(solid)
    assert len(case) == 7 and len(horn) == 2, "AX-12A 参照 STEP の構成を確認してください"
    return compound(case), compound(horn)


def screw_heads(points, z, side=1):
    """M2 キャップねじの露出する頭。ねじ軸・ねじ山は省略。"""
    head = cq.Workplane("XY").circle(1.9).extrude(2)
    socket = cq.Workplane("XY").workplane(offset=2).polygon(6, 1.73).extrude(-1)
    shape = head.cut(socket).val()
    if side < 0:
        shape = shape.rotate(ORIGIN, X, 180)
    return compound(shape.translate((x, y, z)) for x, y in points)


def build_parts():
    case, horn = ax12()
    # AX-12A の +X（ケース長手）を +Z、+Z（ホーン）を +Y に向ける。
    def at_wrist(part):
        return part.rotate(ORIGIN, (1, 1, 1), -120).translate((0, -jaw.FLANGE_Z, 0))

    def at_gripper(part):
        return part.rotate(ORIGIN, X, 180) if jaw.HORN_SIDE < 0 else part

    screws, nuts = bracket_fasteners()
    front_holes = [(x, jaw.FLANGE_HOLE_Y) for x in jaw.FLANGE_HOLES_X]
    return {
        "crane_bracket": cq.Shape.importBrep(str(HERE / "reference/CRANE-link4-bracket.brep")),
        "arm_adapter": arm_adapter(), "bracket_screws": screws, "bracket_nuts": nuts,
        "wrist_AX12A_case": at_wrist(case), "wrist_horn": at_wrist(horn),
        "roll_carrier": roll_carrier(),
        "roll_screws": screw_heads(HORN_HOLES, WEB_FRONT - HEAD_RECESS).rotate(ORIGIN, X, -90),
        "gripper_AX12A_case": at_gripper(case), "gripper_horn": at_gripper(horn),
        "carrier_ear_screws": compound(screw_heads(REAR_HOLES, s * (EAR_OUT - EAR_RECESS), s) for s in (-1, 1)),
        "fixed_jaw": jaw.fixed_jaw(pad_fit=PAD_FIT).val(), "fixed_pad": jaw.fixed_pad().val(),
        "fixed_jaw_screws": compound(screw_heads(front_holes, s * jaw.FIXED_HALF, s) for s in (-1, 1)),
        "moving_jaw": jaw.moving_jaw(pad_fit=PAD_FIT).val(), "moving_pad": jaw.moving_pad().val(),
        "moving_jaw_screws": at_gripper(screw_heads(HORN_HOLES, jaw.HORN_Z + jaw.ARM_T)),
    }


BASE = ("crane_bracket", "arm_adapter", "bracket_screws", "bracket_nuts", "wrist_AX12A_case")
ROTOR = ("wrist_horn", "roll_carrier", "roll_screws")
HAND = ("gripper_AX12A_case", "carrier_ear_screws", "fixed_jaw", "fixed_pad", "fixed_jaw_screws")
CLAW = ("gripper_horn", "moving_jaw", "moving_pad", "moving_jaw_screws")
COLORS = {
    "crane_bracket": (0.53, 0.59, 0.65), "arm_adapter": (0.34, 0.46, 0.58),
    "roll_carrier": (0.96, 0.49, 0.15), "fixed_jaw": (0.11, 0.49, 0.48),
    "moving_jaw": (0.22, 0.66, 0.62), "fixed_pad": (0.13, 0.17, 0.18),
    "moving_pad": (0.13, 0.17, 0.18), "wrist_AX12A_case": (0.26, 0.30, 0.34),
    "gripper_AX12A_case": (0.26, 0.30, 0.34),
}
METAL = (0.62, 0.68, 0.73)


def assembly(parts, roll=0, opening=30):
    if not -ROLL_LIMIT <= roll <= ROLL_LIMIT or not 0 <= opening <= OPEN_LIMIT:
        raise ValueError(f"ロールは ±{ROLL_LIMIT}°、開き角は 0〜{OPEN_LIMIT}° で指定してください")

    def group(name, keys):
        node = cq.Assembly(name=name)
        for key in keys:
            node.add(parts[key], name=key, color=cq.Color(*COLORS.get(key, METAL)))
        return node

    base = group("CRANE_wrist_gripper", BASE)
    rotor = group("wrist_roll", ROTOR)
    hand = group("gripper", HAND)
    hand.add(group("jaw_open", CLAW), loc=cq.Location(cq.Vector(), cq.Vector(Z), opening))
    rotor.add(hand, loc=cq.Location(cq.Vector(HAND_OFFSET)))
    base.add(rotor, loc=cq.Location(cq.Vector(), cq.Vector(Y), roll))
    return base


def check(parts, opening):
    def clear(a, b, message):
        if not a.BoundingBox().wrapped.IsOut(b.BoundingBox().wrapped):
            volume = a.intersect(b).Volume()
            assert volume < 1e-3, f"{message} の干渉 {volume:.3f} mm³"

    def together(keys):
        return compound(parts[k] for k in keys)

    assert jaw.RIB_NECK + 2 * PAD_FIT < jaw.RIB_WIDE, "アリ溝の入口にパッドの抜け止めがありません"
    for name, side in (("fixed_jaw", +1), ("moving_jaw", -1)):
        clear(parts[name], jaw.pad_blank(side, PAD_FIT).val(), f"{name} / TPU アリ溝の遊び")

    for a, b in combinations(BASE, 2):
        clear(parts[a], parts[b], f"{a} / {b}")

    bracket = parts["crane_bracket"]
    adapter = parts["arm_adapter"]
    assert parts["bracket_screws"].distance(bracket) < 1e-4, "ねじ頭が純正の座ぐりに届きません"
    for face, inward in zip(mount.TONGUE_Z, (1, -1)):
        for x, y in BRACKET_HOLES:
            assert adapter.isInside((x + 1.6, y, face + inward)), "純正穴の周囲に取付座がありません"

    # 最終位置から指先へ抜く経路を逆にたどる。最短距離未満の並進では接触しない。
    for name in ("arm_adapter", "bracket_nuts", "wrist_AX12A_case"):
        part = parts[name]
        travel = bracket.BoundingBox().ymax - part.BoundingBox().ymin
        offset = 0.0
        while offset <= travel:
            gap = bracket.distance(part.translate((0, offset, 0)))
            assert gap >= 0.09, f"差し込み経路 {name} / {offset:.2f} mm の隙間 {gap:.3f} mm"
            offset += 0.95 * gap

    flange = [(s * mount.FLANGE_HOLE_X, z) for s in (-1, 1) for z in mount.FLANGE_HOLES_Z[1:]]
    seat_y = mount.BODY_Y - mount.SEAT_T
    gauge = mount.cyl(flange, 2, (seat_y, seat_y + SCREW_LENGTH)).val()
    clear(gauge, together(("arm_adapter", "wrist_AX12A_case")), "背面フランジの M2×6")
    for a, b in combinations(ROTOR, 2):
        clear(parts[a], parts[b], f"{a} / {b}")
    for a, b in combinations(HAND, 2):
        clear(parts[a], parts[b], f"{a} / {b}")
    for a, b in combinations(CLAW, 2):
        clear(parts[a], parts[b], f"{a} / {b}")

    # ホーンはタップの谷径内、ケースは M2 の軸径で、首下全長の通りを検査する。
    hole = mount.xz(WEB_FRONT - HEAD_RECESS).pushPoints(HORN_HOLES)
    gauge = hole.circle(0.75).extrude(SCREW_LENGTH).val()
    clear(gauge, together(("wrist_horn", "roll_carrier")), "ホーンの M2×6")
    for side in (-1, 1):
        # 締付で耳の 0.2 mm の隙間が閉じ、ねじ先が最も深く入る条件。
        seat = cq.Workplane("XY").workplane(offset=side * (jaw.FLANGE_Z + SEAT_T))
        gauge = seat.pushPoints(REAR_HOLES).circle(1).extrude(-side * SCREW_LENGTH).val()
        clear(gauge, parts["gripper_AX12A_case"], "ケース側の M2×6")
        clear(gauge.translate(HAND_OFFSET), parts["roll_carrier"], "結合部の M2 通し穴")

    # ロール軸周りでは全点の Y が一定。この平面を挟む部品は全ロール角で接触しない。
    front_of_base = together(BASE).BoundingBox().ymax
    wrist_parts = together(ROTOR).translate(tuple(-v for v in HAND_OFFSET))
    assert parts["roll_carrier"].BoundingBox().ymin > front_of_base + 1
    assert parts["roll_screws"].BoundingBox().ymin > front_of_base + 1
    clear(wrist_parts, together(HAND), "ホーン・結合部 / グリッパー固定部")
    assert together(HAND).BoundingBox().ymin + PIVOT_Y > front_of_base + 1
    stationary = compound([wrist_parts, together(k for k in HAND if k != "fixed_pad")])
    moving = together(("moving_jaw", "moving_jaw_screws"))
    for angle in sorted({*range(0, OPEN_LIMIT + 1, 5), opening}):
        rigid = moving.rotate(ORIGIN, Z, angle)
        pad = parts["moving_pad"].rotate(ORIGIN, Z, angle)
        horn = parts["gripper_horn"].rotate(ORIGIN, Z, angle)
        assert min(s.BoundingBox().ymin for s in (rigid, pad, horn)) + PIVOT_Y > front_of_base + 1
        clear(compound([rigid, pad]), stationary, f"開き角 {angle}° / 固定部")
        clear(rigid, parts["fixed_pad"], f"開き角 {angle}° / 固定パッド")
        # 閉じ際は左右の TPU を弾性圧縮する設計。
        if angle >= 5:
            clear(pad, parts["fixed_pad"], f"開き角 {angle}° / パッド同士")
        clear(horn, compound([wrist_parts, together(HAND[1:])]), f"開き角 {angle}° / 開閉ホーン周囲")


PRINT_POSES = {
    "arm_adapter": (X, -90), "roll_carrier": (X, 90),
    "fixed_jaw": (Y, -90), "moving_jaw": (Y, 90),
    "fixed_pad": (Y, -90), "moving_pad": (Y, 90),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--roll", type=float, default=0, help="手首のロール角 [deg]")
    parser.add_argument("--opening", type=float, default=30, help="爪の開き角 [deg]")
    parser.add_argument("--out", type=Path, default=HERE, help="出力先")
    args = parser.parse_args()
    parts = build_parts()
    try:
        model = assembly(parts, args.roll, args.opening)
    except ValueError as exc:
        parser.error(str(exc))
    check(parts, args.opening)
    out = args.out.resolve()
    (out / "stl").mkdir(parents=True, exist_ok=True)
    model.export(str(out / "assembly.step"))
    cq.exporters.export(parts["roll_carrier"], str(out / "roll_carrier.step"))
    for name, (axis, angle) in PRINT_POSES.items():
        part = parts[name].rotate(ORIGIN, axis, angle)
        assert len(part.Solids()) == 1 and part.isValid(), name
        part = part.translate((0, 0, -part.BoundingBox().zmin))
        cq.exporters.export(part, str(out / "stl" / f"{name}.stl"), tolerance=0.03, angularTolerance=0.1)
    print(f"ロール {args.roll:g}°、開き角 {args.opening:g}° の STEP と印刷部品 6 点を {out} に出力しました。")


if __name__ == "__main__":
    main()
