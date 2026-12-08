"""AX-12A 6 台で組む SO-101 相当のアーム（フォロワーとリーダー）。長さは mm、角度は deg。

SO-101 と同じ関節構成（旋回・肩・肘・手首曲げ・手首ロール・グリッパー）とリンク長のまま、
サーボを抱える部分を AX-12A のフランジ穴・ホーン・反ホーン側の突起に合わせて作り直す。
手首ロールから先は ../gripper-models/wrist-roll-gripper-ax12 の部品をそのまま使う。
リーダーはベースからグリッパーサーボまでフォロワーと同じで、爪の代わりに握りと引き金を付ける。

座標系: 部品は「その部品が抱えるサーボ」の座標で作る。サーボ座標は Z = ホーン軸（ホーンは +Z）、
        本体は +X へ伸び、次のリンクは -X へ伸びる。肩・肘・手首曲げの 3 台は同じ向きで並ぶ。
        全関節 0° は腕をまっすぐ上に伸ばした姿勢（各サーボの中立）。
実行: uv run --python 3.12 --with cadquery==2.8.0 arm.py
出力: assembly.step / leader.step（--pose の姿勢）と stl/（サポートなしで印刷できる姿勢）。--preview で確認用の画像も出す
"""

import argparse
from importlib import import_module
import math
from pathlib import Path
import sys

import cadquery as cq

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "gripper-models"))
hand = import_module("wrist-roll-gripper-ax12.model")
jaw, mount = hand.jaw, hand.mount
box = jaw.box
ORIGIN, X, Y, Z = hand.ORIGIN, hand.X, hand.Y, hand.Z

# --- SO-101 に合わせる寸法（公式 URDF so101_new_calib の関節間距離） ---
L_UPPER = 116.0  # 肩軸 → 肘軸（SO-101 は 112.57 と 28.0 の合成で 116.0）
L_FORE = 135.0  # 肘軸 → 手首曲げ軸（SO-101 は 135.0）
WRIST_R = 26.0  # 手首曲げ軸 → ロールサーボ背面。ロールのホーン面までは +37 で 63（SO-101 は 61.1）
CABLE_H = 18.0  # 旋回サーボの背面から机まで。コネクタとケーブルの曲げしろ

# --- AX-12A（../gripper-models の計測値に足す分。メーカー STEP から計測） ---
HALF = jaw.FLANGE_Z  # フランジ面は z = ±16
BODY = mount.BODY_Z  # 本体の X 範囲（軸に近い端 〜 遠い端）
STEP_BOX = ((8.9, 32.3), (-9.8, 9.8), (HALF, 19.0))  # 前面中央の一段高い部分
CONN_X, CONN_Y, CONN_H = (25.8, 32.2), 9.7, 3.0  # 背面コネクタの範囲 / 半幅 / 高さ
BOSS_R = jaw.BOSS_D / 2
SERVO_G, STALL_NM = 54.6, 1.5  # 質量 [g] / 失速トルク [N·m]（12 V）

# --- プリンタに合わせて調整するノブ ---
FIT = jaw.FIT  # サーボとの隙間
M2_HOLE, M2_HEAD, M2_TAP = jaw.M2_HOLE, mount.M2_HEAD, mount.M2_TAP
SEAT_T = hand.SEAT_T  # ねじ頭の下に残す肉厚。M2×6 がフランジのナットに届き、ケースの穴底には当たらない
BUSH_FIT = 0.1  # idler_bush と板の穴の隙間（半径）。入らなければ増やし、抜けるなら減らす
PRINT_G_MM3 = 1.24e-3 * 0.8  # 印刷部品の見かけ密度（PLA × 充填率）。トルク見積り用

# --- サーボを抱える部分（holder） ---
IN = HALF + FIT  # 耳の内面
EAR_T = 4.4  # 耳の厚さ。外面は次のリンクの板 (|z| = 21) より内側に収める
EAR_OUT = IN + EAR_T
EAR_X0 = jaw.FLANGE_HOLES_X[0] - 3.25  # 耳の軸側の端。ホーン (半径 11) の外
EAR_HOLES_X = (jaw.FLANGE_HOLES_X[0], jaw.FLANGE_HOLES_X[-1])
END_T = 5.0  # サーボの遠い端に当たる壁
END_X0 = BODY[1] + FIT
END_X1 = END_X0 + END_T
HY = 17.0  # リンクの半高
POCKET_Y, POCKET_H, POCKET_CHAMFER = 10.5, 3.2, 2.0  # 前面の段と背面コネクタが通る溝: 半幅 / 深さ / 入口の面取り
POCKET_X1 = 34.6  # 溝の奥
WINDOW_X0 = 23.5  # 背面コネクタの窓の軸側の端

# --- 関節をまたぐ部分（fork）と idler_bush ---
ARM_GAP = 0.4  # 板の内面をホーン上面より外へ逃がす量。手前のリンクの耳とねじ頭をかわす
ARM_IN, ARM_T = jaw.HORN_Z + ARM_GAP, 4.0  # 板の内面 / 板厚
ARM_OUT = ARM_IN + ARM_T
FORK_LEN = 32.0  # 軸からビームまで。短くするとリンクを短くできるが、可動範囲が狭くなる
WALL = 5.0  # ビームの壁厚
CAP, CAP_CHAMFER = 11.5, 6.0  # 板が軸を越えて伸びる長さ / 角の面取り
GROOVE_W, GROOVE_D = 6.4, 0.8  # ホーン中央ねじの頭を通す溝（ホーンを付けたまま差し込める）
R8 = jaw.HORN_HOLE_R
HORN_HOLES = [(R8, 0), (0, R8), (-R8, 0), (0, -R8)]
BUSH_R, BUSH_T, BUSH_FLANGE_R = 8.0, 2.0, 10.0  # 筒の半径 / つばの厚さ / つばの半径
BUSH_SCREW_X, BUSH_SCREW_Y = 13.5, 5.0  # つばを板に留める M2×6（樹脂に直接ねじ込む）

# --- 手首（座標は wrist-roll-gripper-ax12 と同じ: 原点 = ロールサーボ前フランジの軸中心、+Y が指先） ---
BACK_T = 4.0  # ロールサーボの背面に当てる板
YB = mount.BODY_Y  # ロールサーボの背面
YP = YB - BACK_T
YA = YB - WRIST_R  # 手首曲げ軸
WRIST_HALF = -BODY[0]  # 板の半高。下端はロールサーボの丸い端と同じ面
SIDE_LEN = 22.0  # ロールサーボの側面に沿う補強の長さ
BACK_HOLES_Z = (jaw.FLANGE_HOLES_X[0] - 8, jaw.FLANGE_HOLES_X[-1])

# --- リーダーの手先（座標は so101-gripper-ax12 と同じ: Z = グリッパーサーボの軸、本体と握りは +X、指先は +Y） ---
GRIP_X0 = jaw.GRIP_X + 2.0  # 握りの引き金側の面（印刷面）
MOUNT_X1 = GRIP_X0 + 26.0  # サーボ前面に当てる壁と耳の +X 端
GRIP_T, GRIP_R = 25.0, 8.0  # 握りの厚さ / 縁の丸め（SO-101 純正 Handle_SO101 と同じ）
# 握りの輪郭。純正 Handle_SO101.step の中央断面をなぞった点列で、(GRIP_X0 からの +X, 壁の前面からの +Y)。
# 手の大きさに合わせるなら点列ごと拡大縮小する。
GRIP_TOP = [(0.0, 21.2), (8.8, 25.9), (17.2, 31.2), (25.3, 37.0), (33.4, 42.9), (41.9, 48.1), (51.1, 51.8),
            (60.9, 53.9), (70.8, 55.0)]  # 指先側の縁。付け根 → 先端の角
GRIP_BOTTOM = [(70.8, 55.0), (75.2, 51.0), (79.4, 46.7), (83.3, 42.2), (86.4, 37.1), (88.1, 31.5), (86.5, 25.8),
               (82.1, 21.9), (76.7, 19.2), (71.1, 17.3), (65.4, 15.7), (59.6, 14.2), (53.8, 12.8), (48.0, 11.3),
               (42.4, 9.5), (36.9, 7.2), (32.1, 3.7)]  # 先端を回って手首側の縁
GRIP_TOP_DIR = ((0.90, 0.44), (1.00, 0.06))  # 縁の両端の向き（純正の接線）
GRIP_BOTTOM_DIR = ((0.75, -0.66), (-0.70, -0.72))
GRIP_NECK = 20.8  # 手首側の縁が壁に降りる位置
LEVER_X, LEVER_T = jaw.GRIP_X, 8.0  # 閉じた引き金の握り側の面（印刷面）/ 厚さ
# 人差し指を通す長円の輪。寸法と閉じた位置は SO-101 純正 Trigger_SO101 と同じ。
RING_C = ((-9.2, 29.1), (-6.0, 41.7))  # 指穴の両端の円の中心（閉じた位置）
RING_R, RING_WALL = 8.0, 6.0  # 指穴の両端の半径（幅 16）/ 肉厚
RING_W, RING_Z = 8.0, 1.2  # 輪の幅（軸方向）/ 幅の中心をホーンの反対側へずらす量
RING_CUT = 24.0  # 輪はサーボ軸からこの半径より内側を切り、下の開いた U にする（純正も同じ）
BRIDGE_Y = (jaw.SWING_R + 1.0, jaw.SWING_R + 10.0)  # ホーン側の腕と引き金をつなぐ部分。サーボ本体の外を回る
TRIGGER_OPEN = 45  # 引き金の開き角の上限

# --- ベース ---
SERVO1_Z = CABLE_H + HALF  # 旋回サーボの原点の高さ
DECK_Z, DECK_T = SERVO1_Z + HALF, 3.8  # 天板の下面（サーボ前フランジ面）/ 厚さ
HORN1_Z = SERVO1_Z + jaw.HORN_Z  # 旋回ホーンの上面 = shoulder の下面
DECK_HOLES_X = (jaw.FLANGE_HOLES_X[0] - 8, jaw.FLANGE_HOLES_X[-1])
BASE_WALL = 3.0
FOOT, FOOT_T = 16.0, 4.0  # 机に留める縁の張り出し / 厚さ
M4_HOLE, M4_HEAD = 4.5, 9.0
CABLE_W = 14.0  # 後ろの壁のケーブル出口の幅

# --- 可動範囲（機械角）。check() が干渉なしを確かめる ---
LIMITS = {"pan": (-150, 150), "lift": (-100, 100), "elbow": (-100, 100), "flex": (-80, 100),
          "roll": (-hand.ROLL_LIMIT, hand.ROLL_LIMIT), "opening": (0, hand.OPEN_LIMIT)}
CABLE = 12.0  # 可動範囲の検査で、背面コネクタから後ろへ確保するケーブルの出しろ


def at(origin=ORIGIN, x=X, z=Z):
    """局所座標の原点・X・Z を親の座標で与えて、その配置を返す。"""
    return cq.Location(cq.Plane(origin=origin, xDir=x, normal=z))


def rot(axis, deg):
    return cq.Location(cq.Vector(), cq.Vector(*axis), deg)


S1_AT = at((0, 0, SERVO1_Z), x=(-1, 0, 0))  # 旋回サーボ。本体は後ろ (-X) へ伸びる
PAN_AT = cq.Location((0, 0, HORN1_Z))  # 旋回ホーン上面の中心
S2_IN_PAN = at((0, 0, END_X1), x=(0, 0, -1), z=(0, 1, 0))  # 肩サーボ。本体は下へ、ホーンは +Y
W_IN_FLEX = at((YA, 0, 0), x=(0, 0, -1), z=(0, 1, 0))  # 手首の座標。+Y（指先）が曲げ軸から -X へ向く
J_IN_W = W_IN_FLEX.inverse  # 手首から見た手首曲げサーボの座標
S5_IN_W = cq.Location((0, -HALF, 0)) * rot((1, 1, 1), -120)  # hand.build_parts の at_wrist と同じ
S6_IN_HAND = rot(X, 180) if jaw.HORN_SIDE < 0 else cq.Location()


def cyl(p, d, r, h):
    """点 p から方向 d へ伸びる円柱。"""
    return cq.Solid.makeCylinder(r, h, cq.Vector(*p), cq.Vector(*d))


def m2(part, p, d, length, recess):
    """面上の点 p から d 方向へ M2 の通し穴をあけ、p 側に頭を recess だけ沈める。"""
    return part.cut(cyl(p, d, M2_HOLE / 2, length)).cut(cyl(p, d, M2_HEAD / 2, recess))


def holder():
    """サーボの軸から遠い側を前後のフランジ面で挟む。サーボは軸側から差し込み、M2×6 を 8 本ナットで受ける。"""
    part = box((EAR_X0, END_X1), (-HY, HY), (-EAR_OUT, EAR_OUT)).cut(box((EAR_X0, END_X0), (-HY, HY), (-IN, IN)))
    # 溝の入口は 45° に広げ、板を立てて刷ったときの天井を短くする。
    wide, deep = POCKET_Y + POCKET_CHAMFER, IN + POCKET_H
    profile = [(-wide, IN), (wide, IN), (POCKET_Y, IN + POCKET_CHAMFER), (POCKET_Y, deep),
               (-POCKET_Y, deep), (-POCKET_Y, IN + POCKET_CHAMFER)]
    groove = cq.Workplane("YZ").workplane(offset=EAR_X0).polyline(profile).close().extrude(POCKET_X1 - EAR_X0)
    part = part.cut(groove).cut(groove.mirror("XY"))
    part = part.cut(box((WINDOW_X0, POCKET_X1), (-POCKET_Y, POCKET_Y), (-EAR_OUT, -IN)))  # コネクタとケーブルの窓
    for x in EAR_HOLES_X:
        for y in (-jaw.FLANGE_HOLE_Y, jaw.FLANGE_HOLE_Y):
            for s in (-1, 1):
                part = m2(part, (x, y, s * EAR_OUT), (0, 0, -s), EAR_T + 1, EAR_T - SEAT_T)
    return part


def fork(root, half):
    """関節座標（Z = 軸、リンクは -X）で、軸をまたぐ二枚の板を x = -root まで作る。

    ホーン側 (+Z) は M2×6 を 4 本ホーンにねじ込む。反対側は大穴だけで、差し込んだ後に idler_bush で突起を受ける。
    """
    pts = [(-root, -half), (CAP - CAP_CHAMFER, -half), (CAP, -half + CAP_CHAMFER),
           (CAP, half - CAP_CHAMFER), (CAP - CAP_CHAMFER, half), (-root, half)]
    plate = cq.Workplane("XY").workplane(offset=ARM_IN).polyline(pts).close().extrude(ARM_T)
    seat_t = ARM_T + ARM_GAP  # ホーンに当たる座だけ内側へ出す
    part = plate.union(plate.mirror("XY")).union(cyl((0, 0, jaw.HORN_Z), Z, CAP, ARM_GAP))
    for x, y in HORN_HOLES:
        part = m2(part, (x, y, ARM_OUT), (0, 0, -1), seat_t + 1, seat_t - SEAT_T)
    part = part.cut(cyl((0, 0, jaw.HORN_Z), Z, 3.5, seat_t))  # ホーン中央ねじの逃げ
    part = part.cut(box((0, CAP), (-GROOVE_W / 2, GROOVE_W / 2), (jaw.HORN_Z, jaw.HORN_Z + GROOVE_D)))
    part = part.cut(cyl((0, 0, -ARM_OUT), Z, BUSH_R + BUSH_FIT, ARM_T))
    for y in (-BUSH_SCREW_Y, BUSH_SCREW_Y):
        part = part.cut(cyl((-BUSH_SCREW_X, y, -ARM_OUT), Z, M2_TAP / 2, ARM_T))
    return part


def idler_bush():
    """反ホーン側の板の穴に外から差し、サーボ背面の突起を受けるつば付きの筒（関節座標）。"""
    z0 = -ARM_OUT - BUSH_T
    tab = box((-BUSH_SCREW_X - 3.5, 0), (-BUSH_SCREW_Y - 3.5, BUSH_SCREW_Y + 3.5), (z0, -ARM_OUT))
    part = tab.union(cyl((0, 0, z0), Z, BUSH_FLANGE_R, BUSH_T))
    part = part.union(cyl((0, 0, -ARM_OUT), Z, BUSH_R, ARM_OUT - HALF - jaw.SNAP_GAP))
    part = part.cut(cyl((0, 0, z0), Z, BOSS_R + jaw.SNAP_PLAY, ARM_OUT))
    for y in (-BUSH_SCREW_Y, BUSH_SCREW_Y):
        part = part.cut(cyl((-BUSH_SCREW_X, y, z0), Z, M2_HOLE / 2, BUSH_T))
    return part


def link(length):
    """上腕・前腕。先端側のサーボの座標で作る（根元側の関節軸は x = length）。"""
    beam_x = length - FORK_LEN
    assert beam_x - WALL - END_X1 > 12, "リンクが短すぎます。FORK_LEN を減らしてください"
    part = holder().union(box((END_X1, beam_x), (-HY, HY), (-ARM_OUT, ARM_OUT)))
    # ビームは上下に抜けた枠。ケーブルを通せて、立てたままサポートなしで刷れる。
    part = part.cut(box((END_X1, beam_x - WALL), (-HY, HY), (-ARM_OUT + WALL, ARM_OUT - WALL)))
    return part.union(fork(FORK_LEN + WALL, HY).translate((length, 0, 0)))


def shoulder():
    """肩サーボを立てて抱え、底の壁を旋回ホーンに M2×6 ×4 で留める（肩サーボの座標）。"""
    part = holder()
    for y, z in HORN_HOLES:
        part = m2(part, (END_X0, y, z), X, END_T + 1, END_T - SEAT_T)
    return part.cut(cyl((END_X0, 0, 0), X, 3.5, END_T))


def wrist():
    """手首曲げのホーンと、ロールサーボの背面フランジをつなぐ（手首の座標）。"""
    part = box((-ARM_OUT, ARM_OUT), (YP, YB), BODY)
    for s in (-1, 1):  # 板の付け根をロールサーボの側面まで埋めて、背板との角を太くする
        part = part.union(box(sorted((s * IN, s * ARM_OUT)), (YP, YB + SIDE_LEN), (-WRIST_HALF, WRIST_HALF)))
    part = part.union(fork(WRIST_R, WRIST_HALF).val().moved(J_IN_W))
    part = part.cut(cyl((0, YP, 0), Y, BOSS_R + 0.8, BACK_T))  # 背面の突起の逃げ
    part = part.cut(box((-POCKET_Y, POCKET_Y), (YP, YB), (WINDOW_X0, POCKET_X1)))  # コネクタとケーブルの窓
    for x in (-jaw.FLANGE_HOLE_Y, jaw.FLANGE_HOLE_Y):
        for z in BACK_HOLES_Z:
            part = m2(part, (x, YP, z), Y, BACK_T + 1, BACK_T - SEAT_T)
    return part


def handle():
    """リーダーの握り。SO-101 純正の輪郭をなぞった板で、固定爪と同じ 6 穴でグリッパーサーボの前フランジに留める（グリッパーの座標）。"""
    y_in, half = jaw.FLANGE_Y + FIT, jaw.FIXED_HALF
    y0 = y_in + jaw.WALL_T
    part = box((GRIP_X0, MOUNT_X1), (y_in, y0), (-half, half))
    for z in ((IN, half), (-half, -IN)):  # 上下のフランジに被さる耳
        part = part.union(box((GRIP_X0, MOUNT_X1), (jaw.FLANGE_HOLE_Y - 3, y_in), z))
    holes = cq.Workplane("XY").workplane(offset=-half).pushPoints([(x, jaw.FLANGE_HOLE_Y) for x in jaw.FLANGE_HOLES_X])
    part = part.cut(holes.circle(M2_HOLE / 2).extrude(2 * half))
    top, bottom = ([(GRIP_X0 + u, y0 + v) for u, v in pts] for pts in (GRIP_TOP, GRIP_BOTTOM))
    grip = (cq.Workplane("XY").workplane(offset=-GRIP_T / 2).moveTo(*top[0])
            .spline(top[1:], tangents=GRIP_TOP_DIR, includeCurrent=True)
            .spline(bottom[1:], tangents=GRIP_BOTTOM_DIR, includeCurrent=True)
            .lineTo(GRIP_X0 + GRIP_NECK, y0).lineTo(GRIP_X0, y0).close().extrude(GRIP_T))
    # 丸めるのは曲線の縁だけ。引き金側の面は平らなまま残し、そこを下にして刷る。
    return part.union(grip.edges("%BSPLINE").fillet(GRIP_R))


def trigger():
    """リーダーの引き金。グリッパーサーボのホーンに M2×6 ×4 で留め、輪に人差し指を通す（グリッパーの座標）。"""
    x0, z0, top = LEVER_X - LEVER_T, jaw.HORN_Z, jaw.HORN_Z + jaw.ARM_T
    band = (-RING_Z - RING_W / 2, -RING_Z + RING_W / 2)  # ホーンを +Z として作るので、反対側は負

    def stadium(r):
        (x1, y1), (x2, y2) = RING_C
        angle = math.degrees(math.atan2(y2 - y1, x2 - x1))
        return (cq.Workplane("XY").workplane(offset=band[0]).center((x1 + x2) / 2, (y1 + y2) / 2)
                .slot2D(math.dist(*RING_C) + 2 * r, 2 * r, angle).extrude(RING_W))

    plate = cq.Workplane("XY").workplane(offset=z0)
    part = plate.polyline([(-11, 0), (x0, BRIDGE_Y[1]), (LEVER_X, BRIDGE_Y[1]), (LEVER_X, 0)]).close().extrude(jaw.ARM_T)
    part = part.union(plate.circle(11).extrude(jaw.ARM_T))
    part = part.union(box((x0, LEVER_X), BRIDGE_Y, (band[0], top)))
    part = part.union(stadium(RING_R + RING_WALL).cut(cyl((0, 0, band[0]), Z, RING_CUT, RING_W)))
    part = part.union(box((x0, LEVER_X), (BRIDGE_Y[1] - 1, RING_C[1][1]), band))
    part = part.cut(stadium(RING_R))
    # 握り側を一枚の平面にして、そこを下に刷る。ホーンの穴は平面にかからないよう 45° 回してある。
    part = part.cut(box((LEVER_X, 2 * R8), (-2 * R8, 2 * R8), (z0, top)))
    part = part.cut(plate.polarArray(R8, 45, 360, 4).circle(M2_HOLE / 2).extrude(jaw.ARM_T))
    part = part.cut(plate.circle(3.5).extrude(jaw.ARM_T))  # ホーン中央ねじの逃げ
    return jaw.on_horn_side(part)


def base():
    """旋回サーボを天板から吊る箱。机には縁の M4 ×4 かクランプで固定する（原点 = 机上の旋回軸）。"""
    cav_x = (-BODY[1] - FIT, -BODY[0] + FIT)
    out_x, out_y = (cav_x[0] - BASE_WALL, cav_x[1] + BASE_WALL), IN + BASE_WALL
    top, mid, w = DECK_Z + DECK_T, sum(out_x) / 2, out_x[1] - out_x[0]
    foot_x, foot_y = (out_x[0] - FOOT, out_x[1] + FOOT), out_y + FOOT
    # 縁から壁までは 45° の斜面。天板を下にして刷るとサポートが要らない。
    skirt = (cq.Workplane("XY").workplane(offset=FOOT_T).center(mid, 0).rect(w + 2 * FOOT, 2 * foot_y)
             .workplane(offset=FOOT).rect(w, 2 * out_y).loft())
    part = box(out_x, (-out_y, out_y), (0, top)).union(skirt).union(box(foot_x, (-foot_y, foot_y), (0, FOOT_T)))
    part = part.cut(box(cav_x, (-IN, IN), (0, DECK_Z)))
    part = part.cut(cyl((0, 0, DECK_Z), Z, mount.HORN_R + 1, DECK_T))
    relief = box(cav_x, (-IN, IN), (DECK_Z, DECK_Z + 0.4)).intersect(cyl((0, 0, DECK_Z), Z, 14, 0.4))
    part = part.cut(relief)  # ホーンまわりの 0.25 mm の段の逃げ
    part = part.cut(box((-STEP_BOX[0][1] - 0.4, 0), (-10.2, 10.2), (DECK_Z, top)))  # 前面の段の窓
    for x in DECK_HOLES_X:
        for y in (-jaw.FLANGE_HOLE_Y, jaw.FLANGE_HOLE_Y):
            part = m2(part, (-x, y, top), (0, 0, -1), DECK_T + 1, DECK_T - SEAT_T)
    part = part.cut(box((foot_x[0], cav_x[0]), (-CABLE_W / 2, CABLE_W / 2), (0, CABLE_H - 6)))  # ケーブル出口
    for x in (foot_x[0] + FOOT / 2, foot_x[1] - FOOT / 2):
        for y in (-foot_y + FOOT / 2, foot_y - FOOT / 2):
            part = part.cut(cyl((x, y, 0), Z, M4_HOLE / 2, top)).cut(cyl((x, y, FOOT_T), Z, M4_HEAD / 2, top))
    return part


def compound(*shapes):
    return cq.Compound.makeCompound(list(shapes))


def servo_envelope():
    """可動範囲の検査用に簡略化した AX-12A。本体は幅の広いフランジで包み、ケーブルの出しろを含む。"""
    return compound(
        box(BODY, (-HALF, HALF), (-HALF, HALF)).val(), box(*STEP_BOX).val(),
        box(CONN_X, (-CONN_Y, CONN_Y), (-HALF - CABLE, -HALF)).val(),
        cyl((0, 0, HALF), Z, mount.HORN_R, jaw.HORN_Z - HALF), cyl((0, 0, -HALF - jaw.BOSS_H), Z, BOSS_R, jaw.BOSS_H))


def build_parts():
    case, horn = hand.ax12()
    parts = {k: v for k, v in hand.build_parts().items() if k in hand.ROTOR + hand.HAND + hand.CLAW}
    for key in ("wrist_horn", "gripper_AX12A_case", "gripper_horn"):  # サーボは 6 台とも同じ形状を置く
        del parts[key]
    parts.update(base=base().val(), shoulder=shoulder().val(), upper_arm=link(L_UPPER).val(),
                 forearm=link(L_FORE).val(), wrist=wrist().val(), idler_bush=idler_bush().val(), case=case, horn=horn,
                 handle=handle().val(), trigger=trigger().val())
    parts["trigger_screws"] = parts["moving_jaw_screws"].rotate(ORIGIN, Z, 45)
    return parts


PRINTED = ("base", "shoulder", "upper_arm", "forearm", "wrist", "idler_bush", "handle", "trigger")
ROTOR = tuple(k for k in hand.ROTOR if k != "wrist_horn")
HAND = tuple(k for k in hand.HAND if k != "gripper_AX12A_case")
CLAW = tuple(k for k in hand.CLAW if k != "gripper_horn")
# リーダーは爪を握りと引き金に替える。ねじの位置は爪と同じ。
LEADER_HAND = ("carrier_ear_screws", "handle", "fixed_jaw_screws")
LEADER_CLAW = ("trigger", "trigger_screws")
COLORS = {**hand.COLORS, "base": (0.30, 0.34, 0.40), "shoulder": (0.96, 0.49, 0.15), "upper_arm": (0.34, 0.46, 0.58),
          "forearm": (0.34, 0.46, 0.58), "wrist": (0.96, 0.49, 0.15), "idler_bush": (0.85, 0.72, 0.25),
          "case": (0.26, 0.30, 0.34), "handle": hand.COLORS["fixed_jaw"], "trigger": hand.COLORS["moving_jaw"]}


def assembly(parts, pose, leader=False):
    """pose = (旋回, 肩, 肘, 手首曲げ, 手首ロール, 爪の開き)。leader では爪の開きが引き金の開きになる。"""
    for (name, (low, high)), angle in zip(LIMITS.items(), pose, strict=True):
        if not low <= angle <= high:
            raise ValueError(f"{name} は {low}〜{high}° で指定してください")
    pan, lift, elbow, flex, roll, opening = pose
    if leader and opening > TRIGGER_OPEN:
        raise ValueError(f"リーダーの引き金は 0〜{TRIGGER_OPEN}° で指定してください")

    def group(name, *items, keys=()):
        """items = (名前, 部品, 配置)。keys は親と同じ座標で作ってある既存の部品。"""
        node = cq.Assembly(name=name)
        for key in keys:
            node.add(parts[key], name=key, color=cq.Color(*COLORS.get(key, hand.METAL)))
        for item, key, loc in items:
            node.add(parts[key], name=item, loc=loc, color=cq.Color(*COLORS.get(key, hand.METAL)))
        return node

    def step(length):
        return cq.Location((-length, 0, 0))

    here = cq.Location()
    claw = group("jaw_open", ("S6_horn", "horn", S6_IN_HAND), keys=LEADER_CLAW if leader else CLAW)
    grip = group("gripper", ("S6_case", "case", S6_IN_HAND), keys=LEADER_HAND if leader else HAND)
    grip.add(claw, loc=rot(Z, opening))
    rotor = group("wrist_roll", ("S5_horn", "horn", S5_IN_W), keys=ROTOR)
    rotor.add(grip, loc=cq.Location(cq.Vector(hand.HAND_OFFSET)))
    hand_base = group("wrist_flex", ("wrist", "wrist", here), ("bush_flex", "idler_bush", J_IN_W),
                      ("S5_case", "case", S5_IN_W), ("S4_horn", "horn", J_IN_W))
    hand_base.add(rotor, loc=rot(Y, roll))
    fore = group("elbow_flex", ("S3_horn", "horn", here), ("forearm", "forearm", step(L_FORE)),
                 ("bush_elbow", "idler_bush", here), ("S4_case", "case", step(L_FORE)))
    fore.add(hand_base, loc=step(L_FORE) * rot(Z, flex) * W_IN_FLEX)
    upper = group("shoulder_lift", ("S2_horn", "horn", here), ("upper_arm", "upper_arm", step(L_UPPER)),
                  ("bush_lift", "idler_bush", here), ("S3_case", "case", step(L_UPPER)))
    upper.add(fore, loc=step(L_UPPER) * rot(Z, elbow))
    turn = group("shoulder_pan", ("S1_horn", "horn", cq.Location((0, 0, -HORN1_Z)) * S1_AT),
                 ("shoulder", "shoulder", S2_IN_PAN), ("S2_case", "case", S2_IN_PAN))
    turn.add(upper, loc=S2_IN_PAN * rot(Z, lift))
    root = group("so101_ax12_leader" if leader else "so101_ax12", ("base", "base", here), ("S1_case", "case", S1_AT))
    root.add(turn, loc=PAN_AT * rot(Z, pan))
    return root


def free_range(moving, fixed, step=5, stop=150):
    """moving を原点の Z 軸まわりに回し、fixed に当たらない範囲（負側, 正側）を step 刻みで返す。"""
    def hit(angle):
        return moving.rotate(ORIGIN, Z, angle).intersect(fixed).Volume() > 1e-3

    assert not hit(0), "中立で干渉しています"
    ends = []
    for sign in (-1, 1):
        angle = 0
        while angle < stop and not hit(sign * (angle + step)):
            angle += step
        ends.append(sign * angle)
    return tuple(ends)


def holding_torque(parts, payload_g=0.0):
    """腕を水平に伸ばしたときの肩・肘・手首曲げの保持トルク [N·m]。ねじとケーブルは含まない。"""
    def printed(key, offset, axis=0, sign=-1):
        shape = parts[key]
        return shape.Volume() * PRINT_G_MM3, offset + sign * cq.Shape.centerOfMass(shape).toTuple()[axis]

    reach = L_UPPER + L_FORE
    hand_y = reach - YA  # 手首の座標の Y を、肩軸からの距離に直す
    grip_y = hand_y + hand.HAND_OFFSET[1]
    masses = [printed("upper_arm", L_UPPER), (SERVO_G, L_UPPER - sum(BODY) / 2),
              printed("forearm", reach), (SERVO_G, reach - sum(BODY) / 2),
              printed("wrist", hand_y, 1, 1), (SERVO_G, hand_y - HALF), (SERVO_G, grip_y),
              (payload_g, hand_y + jaw.TIP_Y + hand.HAND_OFFSET[1])]
    masses += [printed(k, hand_y, 1, 1) for k in ("roll_carrier",)]
    masses += [printed(k, grip_y, 1, 1) for k in ("fixed_jaw", "moving_jaw", "fixed_pad", "moving_pad")]
    return {name: sum(9.81e-6 * m * (d - axis) for m, d in masses if d > axis)
            for name, axis in (("lift", 0), ("elbow", L_UPPER), ("flex", reach))}


def check(parts):
    """部品の健全性、サーボ実形状との干渉、各関節の可動範囲を確かめる。可動範囲と保持トルクを返す。"""
    def clear(a, b, message):
        if not a.BoundingBox().wrapped.IsOut(b.BoundingBox().wrapped):
            volume = a.intersect(b).Volume()
            assert volume < 1e-3, f"{message} の干渉 {volume:.3f} mm³"

    for name in PRINTED:
        assert len(parts[name].Solids()) == 1 and parts[name].isValid(), f"{name} が一体の立体になっていません"
    # 座標の向き: 肩を正に回すと腕は前 (+X) へ倒れ、そのとき手首の +Z（カメラ側）は上を向く。
    up = PAN_AT * S2_IN_PAN * rot(Z, 90)
    tip = (up * cq.Location((-1, 0, 0))).toTuple()[0]
    cam = (up * W_IN_FLEX * cq.Location((0, 0, 1))).toTuple()[0]
    assert tip[0] - up.toTuple()[0][0] > 0.99 and cam[2] - (up * W_IN_FLEX).toTuple()[0][2] > 0.99, "関節の向き"

    case, horn, bush = parts["case"], parts["horn"], parts["idler_bush"]
    servo = compound(case, horn)
    clear(parts["base"], servo.moved(S1_AT), "base / 旋回サーボ")
    clear(parts["shoulder"], case, "shoulder / 肩サーボ")
    clear(parts["shoulder"].moved(PAN_AT * S2_IN_PAN), servo.moved(S1_AT), "shoulder / 旋回サーボ")
    for name, length in (("upper_arm", L_UPPER), ("forearm", L_FORE)):
        clear(parts[name], case, f"{name} / 先端側のサーボ")
        clear(compound(parts[name].translate((-length, 0, 0)), bush), servo, f"{name} / 根元側のサーボ")
    clear(parts["wrist"], compound(case.moved(S5_IN_W), horn.moved(S5_IN_W)), "wrist / ロールサーボ")
    clear(compound(parts["wrist"].moved(W_IN_FLEX), bush), servo, "wrist / 手首曲げサーボ")
    # M2×6 の首下全長がケースに当たらない（耳が締まって隙間 FIT が閉じ、ねじ先が最も深く入る条件）。
    for x in EAR_HOLES_X:
        clear(cyl((x, jaw.FLANGE_HOLE_Y, HALF + SEAT_T), (0, 0, -1), 1, 6), case, "フランジの M2×6")
    assert HORN1_Z - (DECK_Z + DECK_T + 2 - (DECK_T - SEAT_T)) >= 0.35, "天板のねじ頭が shoulder に近すぎます"
    # ロール軸に直交する平面を挟んで、手首とその先が離れている。
    assert parts["roll_carrier"].BoundingBox().ymin > parts["wrist"].BoundingBox().ymax + 1

    env = servo_envelope()
    # リーダーの手先。引き金を開いても、握り・サーボ・結合部品に当たらず、ロールサーボの前面より指先側にある。
    grip = compound(case.moved(S6_IN_HAND), horn.moved(S6_IN_HAND))
    carrier = parts["roll_carrier"].translate(tuple(-v for v in hand.HAND_OFFSET))
    clear(parts["handle"], compound(grip, carrier), "handle / グリッパーサーボ")
    clear(parts["trigger"], grip, "trigger / グリッパーサーボ")
    still = compound(parts["handle"], carrier, env.moved(S6_IN_HAND))
    for angle in range(0, TRIGGER_OPEN + 1, 5):
        moved = parts["trigger"].rotate(ORIGIN, Z, angle)
        clear(moved, still, f"引き金 {angle}°")
        assert moved.BoundingBox().ymin + hand.HAND_OFFSET[1] > 1, f"引き金 {angle}° がロールサーボに近すぎます"
    world = (PAN_AT * S2_IN_PAN).inverse  # 机の座標を肩サーボの座標へ
    ranges = {
        "lift": free_range(
            compound(parts["upper_arm"].translate((-L_UPPER, 0, 0)), bush, env.translate((-L_UPPER, 0, 0))),
            compound(parts["shoulder"], env, parts["base"].moved(world), env.moved(world * S1_AT))),
        "elbow": free_range(
            compound(parts["forearm"].translate((-L_FORE, 0, 0)), bush, env.translate((-L_FORE, 0, 0))),
            compound(parts["upper_arm"], env)),
        "flex": free_range(
            compound(parts["wrist"], env.moved(S5_IN_W)).moved(W_IN_FLEX).fuse(bush),
            compound(parts["forearm"], env)),
    }
    for name, (low, high) in ranges.items():
        assert low <= LIMITS[name][0] and high >= LIMITS[name][1], f"{name} は {low}〜{high}° までしか動けません"
    return ranges, holding_torque(parts), holding_torque(parts, 100)


PRINT_POSES = {"base": (X, 180), "shoulder": (Y, 90), "upper_arm": (X, 90), "forearm": (X, 90),
               "wrist": (X, 0), "idler_bush": (X, 0), "handle": (Y, -90), "trigger": (Y, 90)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pose", type=float, nargs=6, default=(0, 20, 70, 0, 0, 30),
                        metavar=("PAN", "LIFT", "ELBOW", "FLEX", "ROLL", "OPEN"), help="組立 STEP の姿勢 [deg]")
    parser.add_argument("--out", type=Path, default=HERE, help="出力先")
    parser.add_argument("--preview", action="store_true", help="確認用の画像 3 枚も出す")
    args = parser.parse_args()
    parts = build_parts()
    try:
        model = assembly(parts, args.pose)
    except ValueError as exc:
        parser.error(str(exc))
    ranges, torque, loaded = check(parts)
    out = args.out.resolve()
    (out / "stl").mkdir(parents=True, exist_ok=True)
    model.export(str(out / "assembly.step"))
    leader = assembly(parts, (*args.pose[:5], min(args.pose[5], TRIGGER_OPEN)), leader=True)
    leader.export(str(out / "leader.step"))
    for name, (axis, angle) in PRINT_POSES.items():
        part = parts[name].rotate(ORIGIN, axis, angle)
        part = part.translate((0, 0, -part.BoundingBox().zmin))
        cq.exporters.export(part, str(out / "stl" / f"{name}.stl"), tolerance=0.03, angularTolerance=0.1)
        print(f"{name}: {parts[name].Volume() * PRINT_G_MM3:.0f} g")
    for name, (low, high) in ranges.items():
        print(f"{name}: 干渉なし {low}〜{high}°（設計範囲 {LIMITS[name][0]}〜{LIMITS[name][1]}°）")
    for name in torque:
        print(f"{name}: 水平に伸ばした保持トルク {torque[name]:.2f} N·m（失速の {torque[name] / STALL_NM:.0%}）、"
              f"爪先に 100 g で {loaded[name]:.2f} N·m（{loaded[name] / STALL_NM:.0%}）")
    if args.preview:  # 描画ウィンドウが一瞬開く
        from cadquery.vis import show
        views = ((model, "preview", (650, -650, 520)), (model, "preview_side", (90, -900, 130)),
                 (leader, "preview_leader", (650, -650, 520)))
        for shown, name, eye in views:
            show(shown, screenshot=str(out / f"{name}.png"), interact=False, width=1100, height=900, trihedron=False,
                 gradient=False, position=eye, focus=(90, 0, 130), viewup=Z, roll=0, elevation=0, azimuth=0)
    print(f"組立 STEP と印刷部品 {len(PRINT_POSES)} 点を {out} に出力しました。")


if __name__ == "__main__":
    main()
