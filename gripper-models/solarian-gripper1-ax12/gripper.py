"""CRANE+ V2 のハンド用サーボ (AX-12A, ID5) で動かす小型の平行グリッパー。

solarian-gripper1 (https://github.com/solarian-dev/solarian-gripper1) の機構を AX-12A 用に小さく作り直したもの:
サーボ軸を指先方向へ向け、ホーンのクランクとリンク 2 本で、MGN7 レール上の 2 つのキャリッジを左右対称に動かす。
上流の STL は使わず、全部品をこのスクリプトで作る（上流はレール 150mm・幅 191mm、こちらはレール 100mm・幅 100mm）。

座標系: 原点 = ホーン軸とサーボ前フランジ面の交点。X = レール方向（開閉方向）、Y = 指先方向、
        Z = サーボ本体が伸びる方向（レールとカメラもこちら側）。
実行: uv run --python 3.12 --with cadquery gripper.py
出力: 各部品の .step（組立姿勢）と .stl（サポートなしで印刷できる姿勢）、確認用の assembly.step

部品（すべて硬質樹脂、pad だけ TPU）:
  base         サーボ前フランジに M2 ×4 で留めるレール台 + カメラ台座
  crank        ホーンに M2 ×4 で留める。両端のピンにリンクが付く
  link ×2      クランクのピンと指のピンをつなぐ
  finger_r/l   キャリッジに M2 ×4 で留める板と指が一体。互いに鏡像
  pad ×2       指のアリ溝に横 (Z 方向) から差し込む（ネジも接着も使わない）
  arm_adapter  サーボ背面フランジに M2 ×6 で留め、手首ブラケットに元のサーボと同じ M2 ×4 で差し込む
  d415_mount   カメラ治具。台座に M3 ×2 で留める（別のカメラに換えるときは治具だけ作り直す）

逆さに付けたいとき（カメラを反対側にしたいとき）は、全体を Y 軸まわりに 180° 回して手首ブラケットに差せばよい。
"""

import itertools
import math

import cadquery as cq

# --- AX-12A の寸法（ROBOTIS の STEP モデルと crane_plus_description のメッシュから計測） ---
BODY_X = 16.0  # 本体の半幅
BODY_Z = (-11.5, 38.5)  # 本体の範囲（軸に近い丸い端 〜 遠い端）
BODY_Y = -32.0  # 背面フランジ面（前フランジ面は y = 0）
FLANGE_HOLE_X = 13.5  # フランジの M2 穴（ナット入り）は x = ±13.5 に並ぶ
FLANGE_HOLES_Z = (6.75, 14.75, 22.75, 30.75)
STEP_X, STEP_Z, STEP_H = 10.0, (8.0, 32.5), 3.0  # 前面中央の一段高い部分: 半幅 / 範囲 / 高さ
HORN_R, HORN_Y = 11.0, 5.0  # ホーンの半径 / 上面
HORN_HOLE_R = 8.0  # ホーンの M2 タップ穴 4 個の配置半径
BOSS_D, BOSS_H = 10.8, 2.8  # 背面、軸まわりの突起
CONN_Z = 13.3  # 背面のコネクタはここより上 (|x| < 9.3)。ケーブルは真後ろへ出る

# --- CRANE+ V2 の手首ブラケット（元のサーボの横フランジを挟んでいた部品。メッシュから計測） ---
BRACKET_H = 32.0  # 上下の耳の内のり（= サーボのフランジ面どうしの距離）
EAR_PITCH = 16.0  # 耳の M2 穴の間隔（手首の中心線から ±8）
EAR_HOLE_Y = 2.5  # サーボ側面から穴までの距離
EAR_X, EAR_T, EAR_LEN = (3.4, 12.6), 3.0, 6.0  # 耳の範囲 (|x|) / 厚さ / サーボ側面からの長さ

# --- MGN7 レール + MGN7C キャリッジ 2 個 ---
RAIL_LEN = 100.0
RAIL_W, RAIL_H = 7.0, 4.8
RAIL_HOLES_X = (-45, -30, 0, 30, 45)  # 台に留める穴。手元のレールの穴位置（標準は端から 5mm、15mm ピッチ）に合わせる
CARR_W, CARR_L, CARR_H = 17.0, 22.5, 8.0  # キャリッジの幅 / 長さ / レール底面から上面まで
CARR_GAP = 1.5  # レール底面からキャリッジ下端まで
CARR_HOLES = (12.0, 8.0)  # キャリッジ上面の M2 ×4 の間隔（幅方向 / レール方向）

# --- プリンタに合わせて調整するノブ ---
FIT = 0.2  # サーボとの隙間
M2_HOLE, M2_HEAD = 2.4, 4.4  # M2 の通し穴 / 頭を沈める穴
M2_TAP = 1.7  # M2 を樹脂に直接ねじ込む下穴（レール固定）。緩ければ小さく
M3_HOLE = 3.4  # M3 通し穴
PIN_HOLE = 3.3  # リンクの穴（M3 を軸に回る）。渋ければ広げ、ガタが気になれば狭める
NUT_W, NUT_T = 5.7, 2.7  # M3 ナット溝の幅 / 厚さ（ナットは二面幅 5.5、厚さ 2.4）
LOCKNUT_T = 4.2  # M3 ナイロンナット（厚さ 4）を沈める深さ
M2NUT_W, M2NUT_T = 4.3, 1.9  # M2 ナット溝の幅 / 厚さ（ナットは二面幅 4、厚さ 1.6）
TONGUE_FIT = 0.1  # 手首ブラケットに差す板と耳の隙間（片側）
PAD_FIT = 0.0  # アリ溝とパッドの隙間。緩ければ負に、入らなければ正に
GAP = 0.5  # 互いに動く部品どうしの隙間

# --- 機構 ---
Y_RAIL = 10.5  # レール底面。この手前にクランク・リンク・ネジ頭が収まる
Z_RAIL = 27.5  # レール中心。キャリッジ下端がクランクの回る範囲より上になる高さ
BLOCK_Z = (19.0, 36.0)  # レール台の範囲（キャリッジの幅と同じ）
WING_T = 6.0  # サーボより外側のレール台の厚さ（裏を削って軽くする）
SEAT_T = 2.5  # ネジ頭の下に残す肉厚（M2×6 がサーボのナットに届く）
CRANK_R = 14.0  # クランクのピン半径。大きいほどストロークが増え、把持力が減る
LINK_L = 30.0  # リンクのピン間距離
OPEN_DEG, CLOSED_DEG = 30.0, 140.0  # クランク角（右指側の腕を +X から +Z へ測る）。0° と 180° は死点
CRANK_T = 6.0  # クランクの厚さ（裏にナイロンナットが沈む）
HORN_SEAT_T = 4.0  # ホーン留めの M2 の頭の下に残す肉厚
HORN_HOLE_DEG = 45.0  # クランクの腕に対するホーン穴の向き
LINK_T = 3.5
PIN_BOSS_R = 4.25  # ピンまわりの肉の半径
HEAD_H = 3.0  # クランク側ピン (M3 キャップボルト) の頭の高さ。指の板の裏を通る

# --- 指 ---
HOLDER_T = 4.0  # キャリッジに留める板の厚さ
CARR_SEAT_T = 2.5  # キャリッジの M2 の頭の下に残す肉厚（M2×5 が 2.5mm 掛かる。キャリッジのネジ穴は浅い）
PIN_DX = 4.0  # 指のピンはキャリッジ中心からこれだけ外側。ストロークがレールの中央に来るように決める
FINGER_W = 16.0  # 指の幅 (Z 方向)
ROOT_T, TIP_T = 8.0, 5.0  # 指の厚さ（根元 / 先）
TIP_W = 10.0  # 指先の幅

# --- TPU パッド ---
GRIP_X = 0.0  # 閉じたときに両パッドが合わさる面
PAD_T = 2.0  # パッドの板厚
PAD_PROUD = 0.5  # 把持面から出っ張る量。閉じると両パッドがこの分ずつ潰れる
PAD_LEN = 40.0
RIB_PITCH = 10.0  # アリ溝の間隔（4 本）
RIB_NECK, RIB_WIDE, RIB_D = 4.0, 6.0, 2.0  # アリの首幅 / 奥の幅 / 深さ

# --- 手首への取付 ---
WRIST_Z = -8.0  # 手首の中心線の高さ。サーボ背面のコネクタが上の耳より上に出るように下げてある
TONGUE_T = 6.5  # 手首ブラケットに差す板の厚さ（= サーボ背面から元のサーボ側面までの距離）
ADAPTER_X = 19.0  # arm_adapter の半幅
WINDOW_X = 10.5  # コネクタ窓の半幅

# --- カメラ取付: レール台の上の台座（どのカメラでも共通） ---
MOUNT_X = 14.0  # 台座の半幅
MOUNT_HOLES_X = (-8.0, 8.0)  # 治具を留める M3 ×2
MOUNT_HOLE_Z = 40.5  # 指の板とキャリッジ (z <= 36) の上を M3 の頭が通る高さ
MOUNT_Z = 44.5  # 台座の上面
NUT_FRONT = 5.0  # ナット溝より前に残す肉厚。治具の板厚 4 と合わせて M3×12 がちょうど届く

# --- カメラ取付: D415 用の治具（寸法は RealSense D400 データシート Figure 10-8） ---
JIG_T = 4.0  # 治具の板厚。D415 の M3 は 3mm までしか入らないので、背面の壁 4mm には M3×6 を使う
JIG_X = 29.0  # 治具の半幅
CAM_W, CAM_D, CAM_H = 99.0, 20.0, 23.0  # D415 の幅 / 奥行 / 高さ
CAM_HOLE_PITCH = 45.0  # 背面の M3 ×2 の間隔（幅方向の中央）
CAM_HOLE_H = 11.5  # 背面の M3 の底面からの高さ。図面に数値がないので中央と仮定し、縦長穴で ±1mm 逃がす
CAM_Y = 10.0  # カメラ前面下端の Y。台座の前面より後ろに置く
CAM_TILT = 40.0  # 光軸を指先側へ倒す角度 [deg]
CAM_VFOV = 40.0  # D415 の垂直視野角 [deg]（視野チェック用）

SEAT = PAD_T - PAD_PROUD  # 指の面は把持面からこの分だけ下げてあり、そこにパッドが載る
CRANK_Y = (HORN_Y, HORN_Y + CRANK_T)
LINK_Y = (CRANK_Y[1] + GAP, CRANK_Y[1] + GAP + LINK_T)
HOLDER_Y = Y_RAIL + CARR_H  # キャリッジ上面 = 指の板の裏面
PAD_Y0 = HOLDER_Y + HOLDER_T + 1  # パッドの根元側の端
TIP_Y = PAD_Y0 + PAD_LEN
RIB_Y = [PAD_Y0 + RIB_PITCH * (i + 0.5) for i in range(4)]
FINGER_TAPER = [(PAD_Y0 + 12, FINGER_W / 2)]  # 指の外形: (Y, 半幅)。ここから指先に向けて TIP_W まで絞る
MOUNT_Y1 = Y_RAIL  # 台座の前面。治具のタブが当たる
TONGUE_Z = (WRIST_Z - BRACKET_H / 2 + TONGUE_FIT, WRIST_Z + BRACKET_H / 2 - TONGUE_FIT)
ADAPTER_Y = (BODY_Y - TONGUE_T, BODY_Y)


def pin_x(deg):
    """クランク角 deg のときの指のピンの X（スライダクランク。ピンは軸と同じ高さ z = 0 を動く）。"""
    t = math.radians(deg)
    return CRANK_R * math.cos(t) + math.sqrt(LINK_L**2 - (CRANK_R * math.sin(t)) ** 2)


D_CLOSED = pin_x(CLOSED_DEG)
STROKE = pin_x(OPEN_DEG) - D_CLOSED  # 指 1 本の移動量。開口幅はこの 2 倍


def box(x, y, z):
    """(min, max) の組 3 つから直方体を作る。"""
    return cq.Workplane("XY").box(x[1] - x[0], y[1] - y[0], z[1] - z[0], centered=False).translate((x[0], y[0], z[0]))


def side_box(s, x, y, z):
    """|x| の範囲で指定した直方体を s = ±1 の側に作る。"""
    return box(sorted((s * x[0], s * x[1])), y, z)


def xz(y1):
    """y = y1 に置いた XZ 作業平面（スケッチの座標は (x, z)）。extrude(t) は -Y 方向へ伸び、y1 - t まで届く。"""
    return cq.Workplane("XZ").workplane(offset=-y1)


def cyl(pts, d, y):
    """(x, z) の各点に、Y 方向の円柱（y = (min, max) の範囲）を作る。"""
    return xz(y[1]).pushPoints(pts).circle(d / 2).extrude(y[1] - y[0])


def spin(part, deg):
    """ホーン軸まわりに、+X から +Z へ向かう向きを正として回す。"""
    return part.rotate((0, 0, 0), (0, 1, 0), -deg)


def taper_to_tip(solid, pts):
    """幅 (Z 方向) を (Y, 半幅) の点列に沿わせ、最後の点から指先に向けて TIP_W まで絞る。"""
    pts = [(-40, pts[0][1]), *pts, (TIP_Y, TIP_W / 2)]
    keep = cq.Workplane("YZ").polyline(pts + [(y, -h) for y, h in reversed(pts)]).close().extrude(100, both=True)
    return solid.intersect(keep)


def pad_blank(side, fit=0.0):
    """パッドの断面（板 + アリ）を Z 方向に押し出したもの。side=+1 が右指 (+X) 側、-1 が左指側。"""
    x_face = GRIP_X - side * PAD_PROUD
    x_seat = GRIP_X + side * SEAT
    x_rib = x_seat + side * (RIB_D + fit)
    pts = [(x_face, PAD_Y0), (x_face, TIP_Y), (x_seat, TIP_Y)]
    for c in reversed(RIB_Y):
        n, w = RIB_NECK / 2 + fit, RIB_WIDE / 2 + fit
        pts += [(x_seat, c + n), (x_rib, c + w), (x_rib, c - w), (x_seat, c - n)]
    pts.append((x_seat, PAD_Y0))
    return cq.Workplane("XY").workplane(offset=-30).polyline(pts).close().extrude(60)


def pad():
    """右指のパッド。Z について対称なので、Y 軸まわりに 180° 回せば左指にも使える。"""
    return taper_to_tip(pad_blank(+1), FINGER_TAPER)


def finger():
    """右指（閉じた姿勢）。キャリッジに留める板と指が一体。左指はこれの鏡像。"""
    x0, xc = SEAT, D_CLOSED - PIN_DX  # 指の面 / キャリッジ中心
    y0, y1 = HOLDER_Y, HOLDER_Y + HOLDER_T
    plate = box((x0, xc + CARR_L / 2), (y0, y1), (-FINGER_W / 2, BLOCK_Z[1]))
    bar = (
        cq.Workplane("XY")
        .workplane(offset=-FINGER_W / 2)
        .polyline([(x0, y0), (x0, TIP_Y), (x0 + TIP_T, TIP_Y), (x0 + ROOT_T, y1), (x0 + ROOT_T, y0)])
        .close()
        .extrude(FINGER_W)
    )
    part = plate.union(taper_to_tip(bar, FINGER_TAPER).cut(pad_blank(+1, PAD_FIT)))
    holes = [(xc + sx * CARR_HOLES[1] / 2, Z_RAIL + sz * CARR_HOLES[0] / 2) for sx in (-1, 1) for sz in (-1, 1)]
    part = part.cut(cyl(holes, M2_HOLE, (y0, y1))).cut(cyl(holes, M2_HEAD, (y0 + CARR_SEAT_T, y1)))
    return part.cut(cyl([(D_CLOSED, 0)], M3_HOLE, (y0, y1)))  # リンクのピン (M3×16 を前から通す)


def link():
    """クランクのピン（原点）から指のピン (LINK_L, 0) へ伸びるリンク。指側は板の裏に届くまで厚くしてある。"""
    bar = xz(LINK_Y[1]).slot2D(LINK_L + 2 * PIN_BOSS_R, 2 * PIN_BOSS_R).extrude(LINK_T).translate((LINK_L / 2, 0, 0))
    boss = cyl([(LINK_L, 0)], 2 * PIN_BOSS_R, (LINK_Y[0], HOLDER_Y - GAP))
    return bar.union(boss).cut(cyl([(0, 0), (LINK_L, 0)], PIN_HOLE, (0, 100)))


def crank():
    """ホーンに載る円板 + 両端のピン座。ピンは M3×10 を前から通し、裏に沈めたナイロンナットで受ける。"""
    pins = [(-CRANK_R, 0), (CRANK_R, 0)]
    body = xz(CRANK_Y[1]).slot2D(2 * (CRANK_R + PIN_BOSS_R), 2 * PIN_BOSS_R).extrude(CRANK_T)
    body = body.union(cyl([(0, 0)], 2 * HORN_R, CRANK_Y))
    horn = [(HORN_HOLE_R * math.cos(a), HORN_HOLE_R * math.sin(a)) for a in (math.radians(HORN_HOLE_DEG + 90 * i) for i in range(4))]
    body = body.cut(cyl(horn, M2_HOLE, CRANK_Y)).cut(cyl(horn, M2_HEAD, (CRANK_Y[0] + HORN_SEAT_T, CRANK_Y[1])))
    body = body.cut(cyl([(0, 0)], 7.5, CRANK_Y))  # ホーン中央ネジの逃げ
    nuts = xz(CRANK_Y[0] + LOCKNUT_T).pushPoints(pins).polygon(6, NUT_W / math.cos(math.pi / 6)).extrude(LOCKNUT_T)
    return body.cut(cyl(pins, M3_HOLE, CRANK_Y)).cut(nuts)


def mount_screws():
    """台座と治具のタブを貫く M3 ×2（Y 方向）の穴。"""
    return cq.Workplane("XZ").pushPoints([(x, MOUNT_HOLE_Z) for x in MOUNT_HOLES_X]).circle(M3_HOLE / 2).extrude(100, both=True)


def camera_boss():
    """レール台の上に立つカメラ台座。ナットは上面の溝から落とし込み、治具が載ると抜けなくなる。"""
    boss = box((-MOUNT_X, MOUNT_X), (0, MOUNT_Y1), (BLOCK_Z[1], MOUNT_Z)).cut(mount_screws())
    y1 = MOUNT_Y1 - NUT_FRONT
    for x in MOUNT_HOLES_X:
        # ナットは角を上下に向けて入るので、穴芯から下へ対角の半分 (3.2) ぶん掘る
        boss = boss.cut(box((x - NUT_W / 2, x + NUT_W / 2), (y1 - NUT_T, y1), (MOUNT_HOLE_Z - 3.3, MOUNT_Z)))
    return boss


def base():
    """レール台。サーボ前面の左右のフランジに載り、M2 ×4 を前から沈めて留める（その上にレールが被さる）。"""
    half = RAIL_LEN / 2
    part = box((-half, half), (0, Y_RAIL), BLOCK_Z)
    for s in (-1, 1):
        part = part.cut(side_box(s, (BODY_X + 3, half), (0, Y_RAIL - WING_T), BLOCK_Z))
    # サーボ前面中央の一段高い部分の逃げ
    part = part.cut(box((-STEP_X - FIT, STEP_X + FIT), (0, STEP_H + FIT), (BLOCK_Z[0], STEP_Z[1] + FIT)))
    flange = [(s * FLANGE_HOLE_X, z) for s in (-1, 1) for z in FLANGE_HOLES_Z[2:]]
    part = part.cut(cyl(flange, M2_HOLE, (0, Y_RAIL))).cut(cyl(flange, M2_HEAD, (SEAT_T, Y_RAIL)))
    part = part.cut(cyl([(x, Z_RAIL) for x in RAIL_HOLES_X], M2_TAP, (Y_RAIL - 6, Y_RAIL)))
    return part.union(camera_boss())


def arm_adapter():
    """サーボ背面に当てる板。下半分が手首ブラケットの上下の耳の間に入り、元のサーボと同じ穴位置で留まる。"""
    y0, y1 = ADAPTER_Y
    z0, z1 = TONGUE_Z
    top = FLANGE_HOLES_Z[-1] + 3.25
    part = box((-ADAPTER_X, ADAPTER_X), (y0, y1), (z0, top))
    # 上半分は左右の柱だけ残す: 中央はコネクタとケーブルの窓、その下は上の耳の通り道
    part = part.cut(box((-WINDOW_X, WINDOW_X), (y0, y1), (z1, top)))
    part = part.cut(box((-EAR_X[1] - 0.4, EAR_X[1] + 0.4), (y0, y1), (z1, z1 + 2 * TONGUE_FIT + EAR_T + 0.4)))
    part = part.cut(cyl([(0, 0)], BOSS_D + 0.8, (y1 - BOSS_H - 0.4, y1)))  # 背面の突起の逃げ
    flange = [(s * FLANGE_HOLE_X, z) for s in (-1, 1) for z in FLANGE_HOLES_Z[1:]]
    part = part.cut(cyl(flange, M2_HOLE, (y0, y1))).cut(cyl(flange, M2_HEAD, (y0, y1 - SEAT_T)))
    # 耳の M2 を受けるナット溝（サーボのフランジと同じく、後ろから差し込む）と、上下からのネジ穴
    yh = y0 + EAR_HOLE_Y
    for x in (-EAR_PITCH / 2, EAR_PITCH / 2):
        for z, s in ((z0, 1), (z1, -1)):
            part = part.cut(box((x - M2NUT_W / 2, x + M2NUT_W / 2), (y0, yh + M2NUT_W / 2), sorted((z + s * 2, z + s * (2 + M2NUT_T)))))
            part = part.cut(cq.Workplane("XY").workplane(offset=min(z, z + s * 7)).center(x, yh).circle(M2_HOLE / 2).extrude(7))
    return part


def cam_point(v, w):
    """カメラ断面上の点 (v: 背面から光軸方向, w: 底面から上) を (y, z) に直す。"""
    t = math.radians(CAM_TILT)
    return (
        CAM_Y + (v - CAM_D) * math.cos(t) + w * math.sin(t),
        MOUNT_Z + JIG_T - (v - CAM_D) * math.sin(t) + w * math.cos(t),
    )


def in_cam_frame(part):
    """背面下端を原点、光軸を +Y、上を +Z として作った形状を、カメラの取付姿勢へ移す。"""
    y, z = cam_point(0, 0)
    return part.rotate((0, 0, 0), (1, 0, 0), -CAM_TILT).translate((0, y, z))


def d415_body():
    """D415 の外形（干渉チェック用。印刷はしない）。"""
    return in_cam_frame(box((-CAM_W / 2, CAM_W / 2), (0, CAM_D), (0, CAM_H)))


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
    jig = cq.Workplane("YZ").workplane(offset=-JIG_X).polyline(profile).close().extrude(2 * JIG_X)
    tab = box((-JIG_X, JIG_X), (MOUNT_Y1, MOUNT_Y1 + JIG_T), (MOUNT_HOLE_Z - 3.5, top))
    jig = jig.union(tab).cut(mount_screws())
    slots = (
        cq.Workplane("XZ")
        .pushPoints([(s * CAM_HOLE_PITCH / 2, CAM_HOLE_H) for s in (-1, 1)])
        .slot2D(M3_HOLE + 2, M3_HOLE, 90)
        .extrude(JIG_T + 1)  # XZ 平面の押し出しは -Y 方向 = カメラ背面から壁の裏へ
    )
    return jig.cut(in_cam_frame(slots))


# --- ここから下は干渉チェックと確認用モデルのための、印刷しない形状 ---


def servo():
    """AX-12A の外形（前面の段、ホーン、背面の突起つき）。"""
    body = box((-BODY_X, BODY_X), (BODY_Y, 0), BODY_Z).union(box((-STEP_X, STEP_X), (0, STEP_H), STEP_Z))
    return body.union(cyl([(0, 0)], 2 * HORN_R, (0, HORN_Y))).union(cyl([(0, 0)], BOSS_D, (BODY_Y - BOSS_H, BODY_Y)))


def rail():
    return box((-RAIL_LEN / 2, RAIL_LEN / 2), (Y_RAIL, Y_RAIL + RAIL_H), (Z_RAIL - RAIL_W / 2, Z_RAIL + RAIL_W / 2))


def carriage():
    """右指のキャリッジ（閉じた姿勢）。レールをまたぐ溝は実物より広めに取る。"""
    xc = D_CLOSED - PIN_DX
    x = (xc - CARR_L / 2, xc + CARR_L / 2)
    block = box(x, (Y_RAIL + CARR_GAP, HOLDER_Y), (Z_RAIL - CARR_W / 2, Z_RAIL + CARR_W / 2))
    return block.cut(box(x, (0, Y_RAIL + RAIL_H + 0.5), (Z_RAIL - RAIL_W / 2 - 0.5, Z_RAIL + RAIL_W / 2 + 0.5)))


def bracket():
    """手首ブラケット: 上下の耳 ×2 ずつと、その後ろの底板。"""
    y0 = ADAPTER_Y[0]
    part = box((-EAR_X[1], EAR_X[1]), (y0 - 3, y0 - 1), (WRIST_Z - 19, WRIST_Z + 19))
    for s in (-1, 1):
        for z in (WRIST_Z + BRACKET_H / 2, WRIST_Z - BRACKET_H / 2 - EAR_T):
            part = part.union(side_box(s, EAR_X, (y0 - 3, y0 + EAR_LEN), (z, z + EAR_T)))
    return part


def pose(deg, pads=True):
    """クランク角 deg のときの可動部品。右側の部品を作り、左側はその回転（指は鏡像）で得る。"""
    t = math.radians(deg)
    pin = (CRANK_R * math.cos(t), CRANK_R * math.sin(t))
    d = pin_x(deg)
    lean = math.degrees(math.atan2(-pin[1], d - pin[0]))  # リンクの向き
    link_r = spin(link(), lean).translate((pin[0], 0, pin[1]))
    # ネジ類: クランク側ピンの頭（リンクの前）と、指側ピンのナイロンナット（リンクの後ろ）
    bolts_r = cyl([pin], 5.5, (LINK_Y[1], LINK_Y[1] + HEAD_H)).union(cyl([(d, 0)], 6.6, (LINK_Y[0] - 4, LINK_Y[0])))
    finger_r = finger().union(carriage())
    if pads:
        finger_r = finger_r.union(pad())
    finger_r = finger_r.translate((d - D_CLOSED, 0, 0))
    return {
        "crank": spin(crank(), deg),
        "link_r": link_r,
        "link_l": spin(link_r, 180),
        "bolts_r": bolts_r,
        "bolts_l": spin(bolts_r, 180),
        "finger_r": finger_r,
        "finger_l": finger_r.mirror("YZ"),
    }


def overlap(a, b):
    return a.intersect(b).val().Volume()


def check(fixed):
    # Y 方向の重なり順: クランク < リンク < クランク側ピンの頭 < 指の板。板の裏はキャリッジ上面と同じ高さ
    assert LINK_Y[1] + HEAD_H + GAP <= HOLDER_Y
    # ストロークがレールに収まること: 閉じたとき左右のキャリッジがぶつからず、開いたときレールから出ない
    xc = D_CLOSED - PIN_DX
    assert xc - CARR_L / 2 > 1 and xc + STROKE + CARR_L / 2 < RAIL_LEN / 2, "キャリッジがレールの範囲を外れる"
    # クランクのピンに通す M3×10 の先が、サーボ前面の段に当たらないこと
    assert LINK_Y[1] - 10 > STEP_H + 1
    # 開から閉まで、固定部品にも可動部品どうしにも食い込まないこと。
    # 閉 (CLOSED_DEG) ではパッドが PAD_PROUD ずつ潰れるので、パッドなしで見る
    angles = [OPEN_DEG + (CLOSED_DEG - OPEN_DEG) * i / 4 for i in range(5)]
    for deg in angles:
        parts = {"fixed": fixed, **pose(deg, pads=deg != CLOSED_DEG)}
        for a, b in itertools.combinations(parts, 2):
            assert overlap(parts[a], parts[b]) < 1e-3, f"{deg:.0f}° で {a} と {b} が干渉"
    # パッドが指のアリ溝に収まること（締まりばめ指定のときは重なるのが正しいので見ない）
    if PAD_FIT >= 0:
        assert overlap(pad(), finger()) < 1e-3
    # アリが溝に掛かっていること: 溝の奥幅が首幅より広くなければ抜けてしまう
    assert RIB_WIDE > RIB_NECK + 2 * max(PAD_FIT, 0)


def check_adapter(adapter, fixed):
    # 背面の板がサーボにも手首ブラケットにも食い込まず、ブラケットがサーボとレール台にも当たらないこと
    arm = bracket()
    assert overlap(adapter, fixed) < 1e-3 and overlap(adapter, arm) < 1e-3 and overlap(arm, fixed) < 1e-3
    # コネクタが上の耳より上に出ていること（ケーブルは耳の上を後ろへ抜ける）
    assert TONGUE_Z[1] + EAR_T + 1 <= CONN_Z, "コネクタが耳に隠れる"
    assert WINDOW_X > 9.3 + 1


def check_camera(fixed, adapter, jig, cam):
    # 治具とカメラが固定部品にもお互いにも食い込まないこと
    assert overlap(jig, fixed) < 1e-3 and overlap(cam, fixed.union(adapter)) < 1e-3 and overlap(cam, jig) < 1e-3
    # 取付インターフェース: 台座より前では、指の板とキャリッジの通り道 (z < 台の上面 + 1) に入らない
    lane = box((-200, 200), (MOUNT_Y1 + 0.01, 200), (-200, BLOCK_Z[1] + 1))
    assert overlap(jig.union(cam), lane) < 1e-3, "治具かカメラが指の通り道に入っている"
    assert MOUNT_HOLE_Z - 3.5 >= BLOCK_Z[1] + 1
    # 指先が垂直視野に入り、指の板の上端（前の角）に隠れないこと
    y, z = cam_point(CAM_D, CAM_H / 2)  # レンズ位置（前面の高さ中央）
    tip = math.degrees(math.atan2(z, TIP_Y - y))  # 指先を見下ろす角度（水平から）
    edge = math.degrees(math.atan2(z - BLOCK_Z[1], HOLDER_Y + HOLDER_T - y))
    assert abs(tip - CAM_TILT) < CAM_VFOV / 2, f"指先が視野外（光軸から {tip - CAM_TILT:.0f}°）"
    assert edge > tip, "指先が指の板に隠れる"
    return tip - CAM_TILT


if __name__ == "__main__":
    base_, crank_, link_, finger_, pad_ = base(), crank(), link(), finger(), pad()
    adapter, jig = arm_adapter(), d415_mount()
    fixed = base_.union(servo()).union(rail())
    check(fixed)
    check_adapter(adapter, fixed)
    below = check_camera(fixed, adapter, jig, d415_body())

    closed = pose(CLOSED_DEG, pads=False)
    # 部品: (組立姿勢の形状, 印刷姿勢にする回転軸, 角度)。印刷で下になる面:
    # base = レールが載る面 / crank, link = 裏面 / 指とパッド = 把持面 / arm_adapter = 後ろの面 / 治具 = +X 面
    parts = {
        "base": (base_, "X", -90),
        "crank": (closed["crank"], "X", 90),
        "link": (closed["link_r"], "X", 90),
        "finger_r": (finger_, "Y", -90),
        "finger_l": (finger_.mirror("YZ"), "Y", 90),
        "pad": (pad_, "Y", -90),
        "arm_adapter": (adapter, "X", 90),
        "d415_mount": (jig, "Y", 90),
    }
    axes = {"X": (1, 0, 0), "Y": (0, 1, 0)}
    for name, (part, axis, angle) in parts.items():
        cq.exporters.export(part, f"{name}.step")
        cq.exporters.export(part.rotate((0, 0, 0), axes[axis], angle), f"{name}.stl")

    # 確認用の組立モデル（閉じた姿勢）。サーボ・レール・キャリッジ・カメラは外形だけ
    asm = cq.Assembly()
    colors = {"servo": "gray30", "rail": "gray70", "carriage": "gray70", "d415": "gray50", "pad": "green3", "bolts": "gray20"}
    shown = {
        "servo": servo(), "rail": rail(), "base": base_, "arm_adapter": adapter, "jig": jig, "d415": d415_body(),
        "crank": closed["crank"], "link_r": closed["link_r"], "link_l": closed["link_l"],
        "bolts_r": closed["bolts_r"], "bolts_l": closed["bolts_l"],
        "finger_r": finger_, "finger_l": finger_.mirror("YZ"), "pad_r": pad_, "pad_l": spin(pad_, 180),
        "carriage_r": carriage(), "carriage_l": carriage().mirror("YZ"),
    }
    for name, part in shown.items():
        asm.add(part, name=name, color=cq.Color(colors.get(name.split("_")[0], "orange")))
    asm.export("assembly.step")

    grams = sum(p.val().Volume() for p, *_ in parts.values()) * 1.24e-3  # PLA 密度。finger は 2 個で 1 回ずつ数えている
    grams += (link_.val().Volume() + pad_.val().Volume()) * 1.24e-3  # link と pad は 2 個ずつ
    print("ok:", ", ".join(parts), "を出力しました（link と pad は 2 個ずつ印刷）")
    print(f"開口幅: 0 〜 {2 * STROKE:.1f} mm（クランク角 {CLOSED_DEG:.0f}° 〜 {OPEN_DEG:.0f}°）")
    print(f"印刷部品の合計: 充填 100% で約 {grams:.0f} g")
    print(f"カメラ: 指先は光軸の {below:.1f}° 下に見える（垂直視野 ±{CAM_VFOV / 2:.0f}°）")
