"""CRANE+ V2 のハンド用サーボ (AX-12A, ID5) に付ける SO-101 風グリッパー（固定爪 + 可動爪 + TPU パッド）。

座標系は AX-12A 基準: Z = ホーン軸（ホーンのある側は HORN_SIDE）、サーボ本体は +X 方向、爪先は +Y 方向。
実行: uv run --python 3.12 --with cadquery gripper.py
出力: fixed_jaw / moving_jaw / d415_mount（硬質樹脂）と fixed_pad / moving_pad（TPU）の
      .step（組立姿勢）と .stl（サポートなしで印刷できる姿勢）
パッドは爪の横 (Z 方向) からアリ溝に差し込むだけで、ネジも接着も使わない。
可動爪はホーン側の腕を M2 ×4 でホーンに留め、反対側の腕は広げてサーボ本体の突起にはめる（遊びのあるガイド）。

カメラは固定爪の「台座」に、カメラごとの治具を M3 ×2 で留める。別のカメラに換えるときは
治具だけ作り直せばよい。治具が守る取付インターフェース:
  - 台座の上面 (|z| = MOUNT_Z) に載り、前面 (y = MOUNT_Y1) にタブを当てる
  - タブを前から M3 ×2（x = MOUNT_HOLES_X, |z| = MOUNT_HOLE_Z、ピッチ 16）で台座のナットに締める
  - 台座以外の場所では |z| < MOUNT_Z に入らない（可動爪とそのネジ頭が通る）
"""

import math

import cadquery as cq

# --- AX-12A の寸法（ROBOTIS の STEP モデルから計測） ---
HORN_Z = 21.0  # ホーン上面
IDLER_Z = -21.0  # 反ホーン側アームの内面（純正ハンドと同じ内幅 42mm）
HORN_HOLE_R = 8.0  # ホーンの M2 タップ穴 4 個の配置半径
FLANGE_Z = 16.0  # フランジ面は z = ±16
FLANGE_Y = 16.0  # 前側フランジの端
FLANGE_HOLES_X = (14.75, 22.75, 30.75)  # 前側フランジの穴位置
FLANGE_HOLE_Y = 13.5
BOSS_D, BOSS_H = 10.8, 2.8  # 反ホーン側、軸まわりの突起の直径 / フランジ面からの高さ

# --- プリンタに合わせて調整するノブ ---
FIT = 0.2  # サーボとの隙間
M2_HOLE = 2.4  # M2 通し穴
SNAP_PLAY = 0.4  # 突起と穴の隙間（半径）。回転が渋ければ増やし、ガタが気になれば減らす
SNAP_GAP = 0.3  # 輪とフランジ面の隙間。腕を (突起の高さ - この値) だけ広げてはめるので、硬くて割れそうなら増やす
PAD_FIT = 0.0  # アリ溝とパッドの隙間。緩ければ負に、入らなければ正に

# --- グリッパー形状 ---
HORN_SIDE = -1  # 可動爪をホーンにネジ留めする側。+1: +Z 側、-1: -Z 側。反対側の腕は突起にはめる
# ponytail: 爪は単純なテーパー形状。SO-101 の肉抜きや曲面は再現していない（必要になったら STEP を編集）
TIP_Y = 76.0  # 回転軸から爪先まで。純正と同じ到達距離（SO-101 は 82）
GRIP_X = 8.0  # 閉じたときに両パッドが合わさる面
SWING_R = 21.0  # 可動爪はこの半径より内側に肉を持たない（サーボ本体を回避）
ARM_T = 4.0  # 可動爪フォークの板厚
EAR_T = 2.5  # 固定爪の耳（フランジに被さる板）の厚さ
WALL_T = 4.0  # 固定爪の壁厚
TIP_T = 5.0  # 爪先の厚さ
TIP_W = 12.0  # 爪先の幅
FIXED_X_END = 34.0  # 固定爪の下端

# --- TPU パッド ---
PAD_T = 2.0  # パッドの板厚
PAD_PROUD = 0.5  # 把持面から出っ張る量。閉じると両パッドがこの分ずつ潰れる
PAD_Y0 = 32.0  # パッドの根元側の端（爪先側は TIP_Y まで）
RIB_Y = (38.0, 48.0, 58.0, 68.0)  # アリ溝の位置
RIB_NECK, RIB_WIDE, RIB_D = 4.0, 6.0, 2.0  # アリの首幅 / 奥の幅 / 深さ

# --- カメラ取付: 固定爪の台座（どのカメラでも共通） ---
CAM_SIDE = +1  # 台座を付ける側。-1: -Z 側（URDF 上、腕を前に倒すと上を向く側）、+1: +Z 側
MOUNT_Z = 29.0  # 台座の上面。可動爪 (z = ±25) とそのネジ頭の上を治具が通れる高さ
MOUNT_X1 = 37.0  # 台座の +X 端
MOUNT_LEN = 12.0  # 台座の Y 方向の長さ
MOUNT_HOLES_X = (15.0, 31.0)  # 治具を留める M3 ×2
MOUNT_HOLE_Z = 24.0
M3_HOLE = 3.4  # M3 通し穴
NUT_W, NUT_T = 5.7, 2.7  # M3 ナット溝の幅 / 厚さ（ナットは二面幅 5.5、厚さ 2.4）。入らなければ広げる
NUT_FRONT = 5.0  # ナット溝より前に残す肉厚。治具の板厚 4 と合わせて M3×12 がちょうど届く

# --- カメラ取付: D415 用の治具（寸法は RealSense D400 データシート Figure 10-8） ---
JIG_T = 4.0  # 治具の板厚。D415 の M3 は 3mm までしか入らないので、背面の壁 4mm には M3×6 を使う
CAM_W, CAM_D, CAM_H = 99.0, 20.0, 23.0  # D415 の幅 / 奥行 / 高さ
CAM_HOLE_PITCH = 45.0  # 背面の M3 ×2 の間隔（幅方向の中央）
CAM_HOLE_H = 11.5  # 背面の M3 の底面からの高さ。図面に数値がないので中央と仮定し、縦長穴で ±1mm 逃がす
CAM_X = GRIP_X  # カメラ中心の X（把持面の真上）
CAM_Y = 20.0  # カメラ前面下端の Y。後ろに下げるほど爪先がよく見えるが、手首側に張り出す
CAM_TILT = 30.0  # 光軸を把持面側へ倒す角度 [deg]。0 だと爪先が視野に入らない
CAM_VFOV = 40.0  # D415 の垂直視野角 [deg]（視野チェック用）

SEAT = PAD_T - PAD_PROUD  # 爪の面は把持面からこの分だけ下げてあり、そこにパッドが載る
FIXED_HALF = FLANGE_Z + FIT + EAR_T
MOUNT_Y0 = FLANGE_Y + FIT  # 台座の後面（固定爪の壁の内面と同じ）
MOUNT_Y1 = MOUNT_Y0 + MOUNT_LEN  # 台座の前面。治具のタブが当たる
JIG_X = (min(CAM_X - CAM_HOLE_PITCH / 2 - 6.5, GRIP_X + SEAT), max(CAM_X + CAM_HOLE_PITCH / 2 + 6.5, MOUNT_X1))
# 爪の外形: (Y, 半幅) の点列。最後の点から爪先に向けて TIP_W まで絞る
MOVING_TAPER = [(SWING_R + 6, (HORN_Z - IDLER_Z) / 2 + ARM_T)]
# 固定爪は壁の前から可動爪の幅まで広げ、そこから先は可動爪と同じ外形にする（把持面が同じ形で合わさる）
FIXED_TAPER = [(FLANGE_Y + FIT + WALL_T, FIXED_HALF), *MOVING_TAPER]


def taper_to_tip(solid, pts):
    """幅 (Z 方向) を (Y, 半幅) の点列に沿わせ、最後の点から爪先に向けて TIP_W まで絞る。"""
    pts = [(-40, pts[0][1]), *pts, (TIP_Y, TIP_W / 2)]
    keep = cq.Workplane("YZ").polyline(pts + [(y, -h) for y, h in reversed(pts)]).close().extrude(100, both=True)
    return solid.intersect(keep)


def pad_blank(side, fit=0.0):
    """パッドの断面（板 + アリ）を Z 方向に押し出したもの。side=+1 が固定爪側、-1 が可動爪側。"""
    x_face = GRIP_X - side * PAD_PROUD
    x_seat = GRIP_X + side * SEAT
    x_rib = x_seat + side * (RIB_D + fit)
    pts = [(x_face, PAD_Y0), (x_face, TIP_Y), (x_seat, TIP_Y)]
    for c in reversed(RIB_Y):
        n, w = RIB_NECK / 2 + fit, RIB_WIDE / 2 + fit
        pts += [(x_seat, c + n), (x_rib, c + w), (x_rib, c - w), (x_seat, c - n)]
    pts.append((x_seat, PAD_Y0))
    return cq.Workplane("XY").workplane(offset=-30).polyline(pts).close().extrude(60)


def fixed_pad():
    return taper_to_tip(pad_blank(+1), FIXED_TAPER)


def moving_pad():
    return taper_to_tip(pad_blank(-1), MOVING_TAPER)


def on_horn_side(part):
    """可動爪まわりの形状はホーンを +Z 側として作り、HORN_SIDE が負なら反対側へ映す。"""
    return part if HORN_SIDE > 0 else part.mirror("XY")


def moving_jaw(pad_fit=None):
    z0, z1 = IDLER_Z - ARM_T, HORN_Z + ARM_T
    x = GRIP_X - SEAT
    base = cq.Workplane("XY").workplane(offset=z0)
    jaw = (
        base.polyline([(-11, 0), (x - TIP_T, TIP_Y), (x, TIP_Y), (x, 0)])
        .close()
        .extrude(z1 - z0)
        .union(base.circle(11).extrude(z1 - z0))
    )
    # サーボが収まる空間をくり抜くと、上下のアームと前方のブリッジだけが残る
    jaw = jaw.cut(cq.Workplane("XY").workplane(offset=IDLER_Z).circle(SWING_R).extrude(HORN_Z - IDLER_Z))
    jaw = taper_to_tip(jaw, MOVING_TAPER).cut(pad_blank(-1, PAD_FIT if pad_fit is None else pad_fit))
    horn = cq.Workplane("XY").workplane(offset=HORN_Z)
    jaw = jaw.cut(horn.polarArray(HORN_HOLE_R, 0, 360, 4).circle(M2_HOLE / 2).extrude(ARM_T))
    jaw = jaw.cut(horn.circle(3.5).extrude(ARM_T))  # ホーン中央ネジの逃げ
    # 反ホーン側: 腕の内側に輪を足し、本体の突起に被せる。輪はフランジ面にも突起にも触れない（ガイドのみ）。
    # 輪の外周は斜面なので、前から押し込むと腕が開いて突起を乗り越え、穴が落ちてはまる
    z_top = -(FLANGE_Z + SNAP_GAP)
    hole_r = BOSS_D / 2 + SNAP_PLAY
    ring = cq.Workplane("XY").workplane(offset=IDLER_Z).circle(hole_r + 4).extrude(z_top - IDLER_Z).faces(">Z").chamfer(BOSS_H - SNAP_GAP)
    return on_horn_side(jaw.union(ring).cut(base.circle(hole_r).extrude(z_top - z0)))


def fixed_jaw(pad_fit=None):
    y_in = FLANGE_Y + FIT  # サーボ前面に当たる壁の内面
    z_in = FLANGE_Z + FIT
    half = FIXED_HALF
    wide = MOVING_TAPER[0][1]  # 把持面は可動爪と同じ幅まで広げる
    x = GRIP_X + SEAT
    jaw = (
        cq.Workplane("XY")
        .workplane(offset=-wide)
        .polyline(
            [
                (x, y_in),
                (x, TIP_Y),
                (x + TIP_T, TIP_Y),
                (FIXED_X_END, y_in + WALL_T),
                (FIXED_X_END, y_in),
            ]
        )
        .close()
        .extrude(2 * wide)
    )
    jaw = taper_to_tip(jaw, FIXED_TAPER).cut(pad_blank(+1, PAD_FIT if pad_fit is None else pad_fit))
    # カメラ側だけは台座より前を治具のタブの下面までに抑える（タブと M3 の頭、ドライバーの通り道）。
    # パッドは切り欠かないので、この角だけ裏当てなしで最大 4mm ほど張り出す
    jaw = jaw.cut(on_cam_side(box((x, 200), (MOUNT_Y1, 200), (MOUNT_HOLE_Z - 5 - FIT, 100))))
    x0, y0 = FLANGE_HOLES_X[0] - 3.25, FLANGE_HOLE_Y - 3
    for z in (z_in, -half):  # 上下フランジに被さる耳
        ear = cq.Workplane("XY").workplane(offset=z).moveTo(x0, y0).rect(FIXED_X_END - x0, y_in - y0, centered=False)
        jaw = jaw.union(ear.extrude(EAR_T))
    holes = cq.Workplane("XY").workplane(offset=-half).pushPoints([(x, FLANGE_HOLE_Y) for x in FLANGE_HOLES_X])
    return jaw.cut(holes.circle(M2_HOLE / 2).extrude(2 * half)).union(camera_boss())


def box(x, y, z):
    """(min, max) の組 3 つから直方体を作る。"""
    return cq.Workplane("XY").box(x[1] - x[0], y[1] - y[0], z[1] - z[0], centered=False).translate((x[0], y[0], z[0]))


def on_cam_side(part):
    """カメラまわりの形状はすべて +Z 側で作り、CAM_SIDE が負なら反対側へ映す。"""
    return part if CAM_SIDE > 0 else part.mirror("XY")


def mount_screws():
    """台座と治具のタブを貫く M3 ×2（Y 方向）の穴。"""
    return cq.Workplane("XZ").pushPoints([(x, MOUNT_HOLE_Z) for x in MOUNT_HOLES_X]).circle(M3_HOLE / 2).extrude(100, both=True)


def camera_boss():
    """固定爪の上に立つカメラ台座。ナットは上面の溝から落とし込み、治具が載ると抜けなくなる。"""
    # 爪の上面より少し下 (FLANGE_Z) から生やして一体にする
    boss = box((GRIP_X + SEAT, MOUNT_X1), (MOUNT_Y0, MOUNT_Y1), (FLANGE_Z, MOUNT_Z)).cut(mount_screws())
    y1 = MOUNT_Y1 - NUT_FRONT
    for x in MOUNT_HOLES_X:
        # ナットは角を上下に向けて入るので、穴芯から下へ対角の半分 (3.2) ぶん掘る
        boss = boss.cut(box((x - NUT_W / 2, x + NUT_W / 2), (y1 - NUT_T, y1), (MOUNT_HOLE_Z - 3.3, MOUNT_Z)))
    return on_cam_side(boss)


def cam_point(v, w):
    """カメラ断面上の点 (v: 背面から光軸方向, w: 底面から上) を、+Z 側での (y, z) に直す。"""
    t = math.radians(CAM_TILT)
    return (
        CAM_Y + (v - CAM_D) * math.cos(t) + w * math.sin(t),
        MOUNT_Z + JIG_T - (v - CAM_D) * math.sin(t) + w * math.cos(t),
    )


def in_cam_frame(part):
    """背面下端を原点、光軸を +Y、上を +Z として作った形状を、カメラの取付姿勢へ移す。"""
    y, z = cam_point(0, 0)
    return on_cam_side(part.rotate((0, 0, 0), (1, 0, 0), -CAM_TILT).translate((0, y, z)))


def d415_body():
    """D415 の外形（干渉チェック用。印刷はしない）。"""
    return in_cam_frame(box((CAM_X - CAM_W / 2, CAM_X + CAM_W / 2), (0, CAM_D), (0, CAM_H)))


def d415_mount():
    """D415 用の治具: 台座に載る底板 + 前タブ + カメラ底面を受けるくさび + 背面をネジ留めする壁。"""
    top = MOUNT_Z + JIG_T
    # YZ 断面を X 方向に押し出すだけの形なので、+X 面を下にすればサポートなしで印刷できる
    profile = [
        (cam_point(-JIG_T, 0)[0], MOUNT_Z),
        (MOUNT_Y1, MOUNT_Z),
        (MOUNT_Y1, top),
        cam_point(CAM_D, 0),
        cam_point(0, 0),
        cam_point(0, CAM_H),
        cam_point(-JIG_T, CAM_H),
        cam_point(-JIG_T, 0),
    ]
    jig = cq.Workplane("YZ").workplane(offset=JIG_X[0]).polyline(profile).close().extrude(JIG_X[1] - JIG_X[0])
    tab = box((GRIP_X + SEAT, JIG_X[1]), (MOUNT_Y1, MOUNT_Y1 + JIG_T), (MOUNT_HOLE_Z - 5, top))
    jig = on_cam_side(jig.union(tab).cut(mount_screws()))
    slots = (
        cq.Workplane("XZ")
        .pushPoints([(CAM_X + s * CAM_HOLE_PITCH / 2, CAM_HOLE_H) for s in (-1, 1)])
        .slot2D(M3_HOLE + 2, M3_HOLE, 90)
        .extrude(JIG_T + 1)  # XZ 平面の押し出しは -Y 方向 = カメラ背面から壁の裏へ
    )
    return jig.cut(in_cam_frame(slots))


def overlap(a, b):
    return a.intersect(b).val().Volume()


def check(fixed, moving, f_pad, m_pad):
    def turn(part, angle):
        return part.rotate((0, 0, 0), (0, 0, 1), angle)

    # 閉 (0°) から 90° 開くまで、爪同士が食い込まないこと
    for angle in (0, 30, 60, 90):
        assert overlap(turn(moving, angle), fixed) < 1e-3, f"{angle}° で爪同士が干渉"
    # 開いた状態では、パッドを付けた爪同士も食い込まないこと（0° ではパッドが PAD_PROUD ずつ潰れる）
    for angle in (30, 60, 90):
        assert overlap(turn(moving.union(m_pad), angle), fixed.union(f_pad)) < 1e-3, f"{angle}° でパッドが干渉"
    # 可動爪はサーボ本体とホーンの入る空間 (半径 SWING_R) にも、反ホーン側の突起にも肉を持たないこと
    z = -(FLANGE_Z + FIT)
    pocket = cq.Workplane("XY").workplane(offset=z).circle(SWING_R - 0.01).extrude(HORN_Z - z)
    boss = cq.Workplane("XY").workplane(offset=-FLANGE_Z - BOSS_H).circle(BOSS_D / 2).extrude(BOSS_H)
    assert overlap(moving, on_horn_side(pocket.union(boss))) < 1e-3
    # 突起にはめる輪は突起に掛かっていて、フランジ面からは浮いていること
    assert FIT < SNAP_GAP < BOSS_H
    # パッドが自分の爪のアリ溝に収まること（締まりばめ指定のときは重なるのが正しいので見ない）
    if PAD_FIT >= 0:
        assert overlap(f_pad, fixed) < 1e-3 and overlap(m_pad, moving) < 1e-3
    # アリが溝に掛かっていること: 溝の奥幅が首幅より広くなければ抜けてしまう
    assert RIB_WIDE > RIB_NECK + 2 * max(PAD_FIT, 0)
    # 固定側と可動側の把持面が同じ形であること（パッドは鏡像なので体積が一致する）
    assert abs(f_pad.val().Volume() - m_pad.val().Volume()) < 1e-3, "固定側と可動側でパッドの外形が違う"


def check_camera(fixed, jig, cam):
    # 治具とカメラが固定爪（台座）にもお互いにも食い込まないこと
    assert overlap(jig, fixed) < 1e-3 and overlap(cam, fixed) < 1e-3 and overlap(cam, jig) < 1e-3
    # 取付インターフェース: 台座より後ろと可動爪側では |z| < MOUNT_Z に入らない（可動爪 + ネジ頭 3mm の通り道）
    assert MOUNT_Z >= HORN_Z + ARM_T + 3
    band = (-MOUNT_Z + 0.01, MOUNT_Z - 0.01)
    lane = box((-200, 200), (-200, MOUNT_Y1 - 0.01), band).union(box((-200, GRIP_X + SEAT - 0.01), (-200, 200), band))
    assert overlap(jig.union(cam), lane) < 1e-3, "治具かカメラが可動爪の通り道に入っている"
    # 爪先が垂直視野に入り、視野の下端が治具の前端（タブ）に遮られないこと
    y, z = cam_point(CAM_D, CAM_H / 2)  # レンズ位置（前面の高さ中央）
    below = math.degrees(math.atan2(z, TIP_Y - y)) - CAM_TILT  # 爪先が光軸より何度下に見えるか
    assert abs(below) < CAM_VFOV / 2, f"爪先が視野外（光軸から {below:.0f}°）"
    drop = (MOUNT_Y1 + JIG_T - y) * math.tan(math.radians(CAM_TILT + CAM_VFOV / 2))
    assert z - drop > MOUNT_Z + JIG_T, "視野の下端が治具に遮られる"
    return below


if __name__ == "__main__":
    fixed, moving, f_pad, m_pad = fixed_jaw(), moving_jaw(), fixed_pad(), moving_pad()
    jig = d415_mount()
    check(fixed, moving, f_pad, m_pad)
    below = check_camera(fixed, jig, d415_body())
    # 把持面を下にするとサポートなしで印刷できる（固定側は -90°、可動側は +90° 回す）。治具は +X 面を下にする
    parts = {"fixed_jaw": (fixed, -90), "fixed_pad": (f_pad, -90), "moving_jaw": (moving, 90), "moving_pad": (m_pad, 90)}
    parts["d415_mount"] = (jig, 90)
    for name, (part, flip) in parts.items():
        cq.exporters.export(part, f"{name}.step")
        cq.exporters.export(part.rotate((0, 0, 0), (0, 1, 0), flip), f"{name}.stl")
    print("ok:", ", ".join(parts), "を出力しました")
    print(f"カメラ: 爪先は光軸の {below:.1f}° 下に見える（垂直視野 ±{CAM_VFOV / 2:.0f}°）")
