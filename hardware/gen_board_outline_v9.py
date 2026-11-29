"""板即机架 v9 DXF (ESP32-S3-N16R8 + 8520 有刷空心杯 + 55mm 桨):
  - 对角轴距 118.8 mm (D = 42.002 mm), 整体包络 98.60 x 98.60 mm (≤100x100 嘉立创免费档)
  - 中心岛: 48 x 60 mm, R18 大圆角 (52.5mm ESP32-S3 上下各留 3.75mm 余量, 左右边条各 11.25mm;
            55mm 桨盘距中心岛边缘 +1.37 mm, 距 ESP32-S3 +5.72 mm)
  - 机臂: 宽 10.0 mm, 臂-岛与臂-电机环连接处均做 R4.0 mm 凹圆角消除应力集中
  - 电机位: 4x 8520 闭口铣槽 φ8.7 mm (适配嘉立创 ±0.15~0.20mm 铣边公差), 外径 φ14.6 mm (壁厚 2.95 mm)
  - 电池绑带槽: 2x 2.5 x 14.0 mm 圆端跑道槽, 位于 x = ±19.75 mm (距外缘壁厚 3.00 mm, 距 ESP32 外缘 5.75 mm)
  - DXF (R2000 AC1015, 单位 mm) 仅含 2 个生产图层:
      BOARD  - 外板框闭合 LWPOLYLINE (逆时针 CCW, 无重复/零长顶点)
      CUTOUT - 4x 电机圆孔 CIRCLE + 2x 绑带槽闭合 LWPOLYLINE (顺时针 CW)
    不含任何参考线, 可直接导入嘉立创 EDA (EasyEDA)。

用法:
  python gen_board_outline_v9.py
  python gen_board_outline_v9.py --preview <output.png>
依赖: shapely (可选 matplotlib 用于生成标注预览图)。
"""
import argparse
import math
import os
from shapely.geometry import box, LineString, Point, Polygon
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

# ===================== PARAMS (mm) =====================
WHEELBASE = 118.8   # 对角轴距 (D = 42.002 mm, BBox = 98.60 x 98.60 mm <= 100mm)
RING_OD   = 14.6    # 电机环外径 (壁厚 = (14.6 - 8.7)/2 = 2.95 mm)
RING_ID   = 8.7     # 8520 电机铣孔内径 (实测 ~8.5mm + 铣边公差余量, 配合胶带/热缩/B-7000 固定)
CTR_W     = 48.0    # 中心岛宽 (X, 25.5mm ESP32 两侧各留 11.25mm 边条)
CTR_H     = 60.0    # 中心岛长 (Y, 52.5mm ESP32-S3 上下各留 3.75mm 余量)
CTR_RAD   = 18.0    # 中心岛圆角半径 (确保 55mm 桨与 48x60 中心岛净空 +1.37mm >= +1.0mm)
ARM_W     = 10.0    # 机臂宽度 (无缺口实心臂, 兼顾 2mm+ 电机铜箔与耐摔强度)
FILLET_R  = 4.0     # 臂-岛 / 臂-环 凹圆角半径 (消除锐角应力集中)

SLOT_X    = 19.75   # 电池绑带槽中心 X (外侧留 3.00mm 桥壁, 内侧距 ESP32 外缘 5.75mm)
SLOT_W    = 2.5     # 绑带槽宽 (圆端半径 1.25mm)
SLOT_L    = 14.0    # 绑带槽总长 (y in [-7.0, +7.0])

PROP_D    = 55.0    # 55mm 螺旋桨 (仅用于净空校验与预览)
ESP_W     = 25.5    # ESP32-S3-N16R8 板宽 (排针间距 22.86mm, 排母外缘 ±12.70mm)
ESP_H     = 52.5    # ESP32-S3-N16R8 板长

BUF_RES   = 48      # 弧段细分 (每 90° 段数)
SIMPLIFY  = 0.005   # 简化弦差上限 (mm)
MIN_SEG   = 1e-3    # 去除过短/重复顶点阈值 (mm)
# ======================================================

RING_R = RING_OD / 2.0
HOLE_R = RING_ID / 2.0
PROP_R = PROP_D / 2.0
D = (WHEELBASE / 2.0) / math.sqrt(2.0)  # 41.7193 mm

# Quad-X 电机编号与转向 (FRD 机体系: +Y_pcb = 机头 +X_b, +X_pcb = 右翼 +Y_b)
MOTORS = [
    ("M1", "FR/CCW",  D,  D),
    ("M2", "RR/CW",   D, -D),
    ("M3", "RL/CCW", -D, -D),
    ("M4", "FL/CW",  -D,  D),
]


def clean_ring_coords(coords, min_seg=MIN_SEG):
    """去除闭合重复尾点与过短/零长线段, 保证 EasyEDA DXF 导入无自交或零长告警。"""
    pts = list(coords)
    if len(pts) > 1 and math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) < min_seg:
        pts = pts[:-1]
    cleaned = []
    for p in pts:
        if not cleaned or math.hypot(p[0] - cleaned[-1][0], p[1] - cleaned[-1][1]) >= min_seg:
            cleaned.append((p[0], p[1]))
    while len(cleaned) > 2 and math.hypot(cleaned[0][0] - cleaned[-1][0], cleaned[0][1] - cleaned[-1][1]) < min_seg:
        cleaned.pop()
    return cleaned


def build_geometry():
    # 1. 中心岛 (46 x 56, R14)
    ctr = box(
        -(CTR_W / 2.0 - CTR_RAD), -(CTR_H / 2.0 - CTR_RAD),
         (CTR_W / 2.0 - CTR_RAD),  (CTR_H / 2.0 - CTR_RAD),
    ).buffer(CTR_RAD, resolution=BUF_RES)

    # 2. 四臂 + 四电机环
    parts = [ctr]
    for _, _, cx, cy in MOTORS:
        parts.append(LineString([(0.0, 0.0), (cx, cy)]).buffer(ARM_W / 2.0, resolution=BUF_RES))
        parts.append(Point(cx, cy).buffer(RING_R, resolution=BUF_RES))

    raw = unary_union(parts)
    if hasattr(raw, "geoms"):
        raw = max(raw.geoms, key=lambda g: g.area)

    # 3. 形态学闭运算 (+FILLET_R 后 -FILLET_R): 精确生成凹圆角, 保持凸圆弧外径不变
    board_outer = raw.buffer(FILLET_R, resolution=BUF_RES).buffer(-FILLET_R, resolution=BUF_RES)
    if hasattr(board_outer, "geoms"):
        board_outer = max(board_outer.geoms, key=lambda g: g.area)
    board_outer = board_outer.simplify(SIMPLIFY, preserve_topology=True)
    board_outer = orient(board_outer, sign=1.0)  # 外轮廓 CCW

    assert board_outer.is_valid and board_outer.is_simple, "Invalid outer board polygon!"

    # 4. 内部开槽: 4x 电机圆 + 2x 圆端电池绑带槽
    motor_circles = [(cx, cy, HOLE_R) for _, _, cx, cy in MOTORS]

    slot_half_straight = (SLOT_L - SLOT_W) / 2.0
    strap_slots = []
    for sx in (-1.0, 1.0):
        slot_poly = LineString([
            (sx * SLOT_X, -slot_half_straight),
            (sx * SLOT_X,  slot_half_straight),
        ]).buffer(SLOT_W / 2.0, resolution=24)
        slot_poly = slot_poly.simplify(SIMPLIFY, preserve_topology=True)
        slot_poly = orient(slot_poly, sign=-1.0)  # 内槽 CW
        assert slot_poly.is_valid and slot_poly.is_simple, "Invalid strap slot polygon!"
        strap_slots.append(slot_poly)

    # 净面积计算用几何体
    cutout_union = unary_union(
        [Point(cx, cy).buffer(r, resolution=BUF_RES) for cx, cy, r in motor_circles]
        + strap_slots
    )
    board_net = board_outer.difference(cutout_union)

    return ctr, board_outer, board_net, motor_circles, strap_slots


def write_dxf(dxf_path, board_outer, motor_circles, strap_slots):
    """写出生产级 R2000 (AC1015, 单位 mm) DXF, 仅含 BOARD 与 CUTOUT 图层。"""
    ext = clean_ring_coords(board_outer.exterior.coords)
    slot_rings = [clean_ring_coords(s.exterior.coords) for s in strap_slots]

    lines = []
    h = 0x10

    def handle():
        nonlocal h
        v = "%X" % h
        h += 1
        return v

    # HEADER: AC1015 (R2000) + $INSUNITS=4 (mm)
    lines += [
        "0", "SECTION",
        "2", "HEADER",
        "9", "$ACADVER", "1", "AC1015",
        "9", "$INSUNITS", "70", "4",
        "0", "ENDSEC",
    ]
    lines += ["0", "SECTION", "2", "ENTITIES"]

    # BOARD: 外板框闭合 LWPOLYLINE (CCW)
    lines += [
        "0", "LWPOLYLINE",
        "5", handle(),
        "8", "BOARD",
        "90", str(len(ext)),
        "70", "1",
    ]
    for x, y in ext:
        lines += ["10", "%.4f" % x, "20", "%.4f" % y]

    # CUTOUT: 4x 电机圆孔 CIRCLE
    for cx, cy, r in motor_circles:
        lines += [
            "0", "CIRCLE",
            "5", handle(),
            "8", "CUTOUT",
            "10", "%.4f" % cx,
            "20", "%.4f" % cy,
            "30", "0.0",
            "40", "%.4f" % r,
        ]

    # CUTOUT: 2x 电池绑带槽闭合 LWPOLYLINE (CW)
    for ring in slot_rings:
        lines += [
            "0", "LWPOLYLINE",
            "5", handle(),
            "8", "CUTOUT",
            "90", str(len(ring)),
            "70", "1",
        ]
        for x, y in ring:
            lines += ["10", "%.4f" % x, "20", "%.4f" % y]

    lines += ["0", "ENDSEC", "0", "EOF"]

    with open(dxf_path, "w", encoding="ascii", newline="\n") as f:
        f.write("\n".join(lines) + "\n")

    return len(ext), [len(r) for r in slot_rings]


def print_metrics(ctr, board_outer, board_net, strap_slots, n_ext, n_slots):
    xs, ys = board_outer.exterior.xy
    w_all = max(xs) - min(xs)
    h_all = max(ys) - min(ys)
    adj_dist = 2.0 * D
    m1_pt = Point(D, D)

    esp_box = box(-ESP_W / 2.0, -ESP_H / 2.0, ESP_W / 2.0, ESP_H / 2.0)
    d_island = ctr.distance(m1_pt)
    d_esp = esp_box.distance(m1_pt)

    area_cm2 = board_net.area / 100.0
    mass_16 = area_cm2 * 0.32  # 1.6mm FR4 + 1oz Cu + soldermask ~0.32 g/cm^2
    mass_12 = area_cm2 * 0.24  # 1.2mm FR4 ~0.24 g/cm^2

    print("==================== BOARD OUTLINE v9 METRICS ====================")
    print(f"BBox            : x[{min(xs):.3f}, {max(xs):.3f}] y[{min(ys):.3f}, {max(ys):.3f}] => {w_all:.2f} x {h_all:.2f} mm (JLCPCB <=100mm: {'PASS' if max(w_all,h_all)<=100.0 else 'FAIL'})")
    print(f"Wheelbase       : diagonal={WHEELBASE:.1f} mm | adjacent={adj_dist:.2f} mm | motor center=(+/-{D:.3f}, +/-{D:.3f})")
    print(f"Center Island   : {CTR_W:.1f} x {CTR_H:.1f} mm (R{CTR_RAD:.1f}) | side strips outside ESP32({ESP_W}w) = {(CTR_W-ESP_W)/2.0:.2f} mm each")
    print(f"Arms & Fillets  : arm_w={ARM_W:.1f} mm | concave fillet R={FILLET_R:.1f} mm (arm-island & arm-ring)")
    print(f"Motor Rings (x4): OD=phi{RING_OD:.1f} mm | ID=phi{RING_ID:.1f} mm (closed milled) | wall={(RING_OD-RING_ID)/2.0:.2f} mm")
    print(f"Prop Clearance  : prop=phi{PROP_D:.0f} (R={PROP_R:.1f}) | prop-prop={adj_dist-PROP_D:.2f} mm | island={d_island-PROP_R:+.2f} mm | ESP32={d_esp-PROP_R:+.2f} mm")
    for idx, s in enumerate(strap_slots):
        wall_out = board_outer.exterior.distance(s)
        clr_esp = esp_box.distance(s)
        print(f"Strap Slot #{idx+1}   : {SLOT_W:.1f} x {SLOT_L:.1f} mm @ x={'-' if idx==0 else '+'}{SLOT_X:.2f} | outer_wall={wall_out:.2f} mm | clr_to_ESP32={clr_esp:.2f} mm")
    print(f"Area & Est Mass : net_area={area_cm2:.2f} cm^2 | 1.6mm FR4 ~={mass_16:.1f} g (1.2mm FR4 ~={mass_12:.1f} g)")
    print(f"DXF Hygiene     : BOARD vertices={n_ext} (CCW) | CUTOUT=4 CIRCLEs + 2 slots {n_slots} (CW) | valid={board_outer.is_valid} simple={board_outer.is_simple}")
    print("==================================================================")


def render_preview(png_path, board_outer, motor_circles, strap_slots):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, FancyBboxPatch, Polygon as MplPolygon, Rectangle

    fig, ax = plt.subplots(figsize=(11, 11), dpi=180)
    ax.set_facecolor("#F8FAFC")

    # 1. 100x100mm JLCPCB 免费打样边界
    ax.add_patch(Rectangle(
        (-50, -50), 100, 100,
        fill=False, edgecolor="#94A3B8", linestyle="--", linewidth=1.2, zorder=1
    ))
    ax.text(0.0, 50.8, "JLCPCB 100 x 100 mm Free Tier Boundary (v9 BBox: 98.60 x 98.60 mm)",
            fontsize=8.2, color="#475569", ha="center", va="bottom", fontweight="bold")

    # 2. 55mm 螺旋桨扫掠圆
    for name, role, cx, cy in MOTORS:
        ax.add_patch(Circle(
            (cx, cy), PROP_R,
            facecolor="#38BDF8", alpha=0.10, edgecolor="#0284C7",
            linestyle=":", linewidth=1.3, zorder=2
        ))

    # 3. PCB 主体 (FR4 绿油)
    bx, by = board_outer.exterior.xy
    ax.add_patch(MplPolygon(
        list(zip(bx, by)), closed=True,
        facecolor="#166534", alpha=0.88, edgecolor="#052E16", linewidth=1.6, zorder=3
    ))

    # 4. 4x 电机圆孔 + 标注
    for name, role, cx, cy in MOTORS:
        ax.add_patch(Circle((cx, cy), HOLE_R, facecolor="#F8FAFC", edgecolor="#052E16", linewidth=1.2, zorder=4))
        ax.plot(cx, cy, "+", color="#DC2626", markersize=5, zorder=5)
        tx = cx + (10.5 if cx > 0 else -10.5)
        ty = cy + (10.0 if cy > 0 else -10.0)
        ax.text(
            cx, cy + (10.8 if cy > 0 else -11.5),
            f"{name} ({role})\nID φ8.7 / OD φ14.6",
            fontsize=7.5, fontweight="bold", color="#0F172A",
            ha="center", va="center",
            bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#CBD5E1", alpha=0.9),
            zorder=12,
        )

    # 5. 2x 电池绑带槽
    for s in strap_slots:
        sx, sy = s.exterior.xy
        ax.add_patch(MplPolygon(
            list(zip(sx, sy)), closed=True,
            facecolor="#F8FAFC", edgecolor="#052E16", linewidth=1.1, zorder=4
        ))
    ax.text(-SLOT_X, 0.0, "Strap\n2.5x14", fontsize=6.2, color="#0F172A", ha="center", va="center", rotation=90, zorder=11)
    ax.text( SLOT_X, 0.0, "Strap\n2.5x14", fontsize=6.2, color="#0F172A", ha="center", va="center", rotation=90, zorder=11)

    # 6. ESP32-S3-N16R8 轮廓 + 2.54mm 排母 + 板载 WiFi 天线禁铜区 (+Y 机头端)
    ax.add_patch(Rectangle(
        (-ESP_W / 2.0, -ESP_H / 2.0), ESP_W, ESP_H,
        facecolor="#1E293B", alpha=0.22, edgecolor="#FACC15",
        linestyle="-", linewidth=1.6, zorder=6
    ))
    # 排母条 (x = ±11.43, 宽 2.54mm -> ±10.16..±12.70)
    for sx in (-1.0, 1.0):
        ax.add_patch(Rectangle(
            (sx * 11.43 - 1.27, -24.5), 2.54, 49.0,
            facecolor="#F59E0B", alpha=0.45, edgecolor="#B45309", linewidth=0.8, zorder=7
        ))
    # ESP32-S3 板载 2.4GHz WiFi 天线禁铜区 (非独立模块, 仅底部勿铺铜/GND, y in [+19, +29.5])
    ax.add_patch(Rectangle(
        (-9.5, 19.0), 19.0, 10.5,
        facecolor="#EF4444", alpha=0.35, edgecolor="#DC2626",
        linestyle="--", linewidth=1.3, hatch="///", zorder=8
    ))
    ax.text(0.0, 24.25, "ESP32-S3 Onboard WiFi Antenna\nKeep-Out (No GND copper below)",
            fontsize=5.8, fontweight="bold",
            color="#FEF2F2", ha="center", va="center", zorder=11)
    # USB-C 端标注 (-Y 机尾)
    ax.add_patch(Rectangle((-4.5, -27.2), 9.0, 3.0, facecolor="#CBD5E1", edgecolor="#334155", linewidth=0.9, zorder=8))
    ax.text(0.0, -25.7, "USB-C", fontsize=5.8, fontweight="bold", color="#0F172A", ha="center", va="center", zorder=11)

    # 7. GY-521 (MPU6050) 居中于 (0,0), 位于 ESP32 排母隧道内 (15.5 x 20.5)
    ax.add_patch(Rectangle(
        (-7.75, -10.25), 15.5, 20.5,
        facecolor="#2563EB", alpha=0.55, edgecolor="#93C5FD", linewidth=1.3, zorder=8
    ))
    ax.plot(0, 0, "o", color="#FEF08A", markersize=4, zorder=10)
    ax.text(0.0, 0.0, "MPU6050\nGY-521\n(0, 0) CG\n15.5x20.5", fontsize=6.5, fontweight="bold",
            color="white", ha="center", va="center", zorder=11)

    # 8. QMC5883P (GY-271, 14.5x13.5) 位于机尾静音区 (0, -18.5), 远离升压电感与电源主干
    ax.add_patch(Rectangle(
        (-7.25, -25.25), 14.5, 13.5,
        facecolor="#7C3AED", alpha=0.60, edgecolor="#DDD6FE", linewidth=1.2, zorder=8
    ))
    ax.text(0.0, -18.5, "QMC5883P\n(0x2C, 14.5x13.5)\nMag Quiet Zone", fontsize=5.8, fontweight="bold",
            color="white", ha="center", va="center", zorder=11)

    # 9. Mini 5V Boost (板载 MT3608+屏蔽电感 或 迷你固定5V, 9x9.5) @ (+18.2, +12.5)
    ax.add_patch(Rectangle(
        (18.2 - 4.5, 12.5 - 4.75), 9.0, 9.5,
        facecolor="#EA580C", alpha=0.75, edgecolor="#FED7AA", linewidth=1.1, zorder=8
    ))
    ax.text(18.2, 12.5, "5V\nBoost\n9x9.5", fontsize=6.0, fontweight="bold",
            color="white", ha="center", va="center", zorder=11)

    # 10. PH2.0 电池座 + 470uF 滤波电容 (前左侧边条, 星型接地点)
    ax.add_patch(Rectangle(
        (-19.5 - 3.25, 11.8 - 3.75), 6.5, 7.5,
        facecolor="#E11D48", alpha=0.78, edgecolor="#FECDD3", linewidth=1.1, zorder=8
    ))
    ax.text(-19.5, 11.8, "PH2.0\nVBAT", fontsize=5.8, fontweight="bold",
            color="white", ha="center", va="center", zorder=11)
    ax.add_patch(Circle((-17.8, 19.0), 3.15, facecolor="#0EA5E9", alpha=0.80, edgecolor="#E0F2FE", linewidth=1.0, zorder=8))
    ax.text(-17.8, 19.0, "470uF", fontsize=5.2, fontweight="bold", color="white", ha="center", va="center", zorder=11)

    # 11. Arm Switch 拨动开关 @ (+19.5, -12.0)
    ax.add_patch(Rectangle(
        (19.5 - 2.25, -12.0 - 4.0), 4.5, 8.0,
        facecolor="#14B8A6", alpha=0.80, edgecolor="#CCFBF1", linewidth=1.0, zorder=8
    ))
    ax.text(19.5, -12.0, "ARM\nSW", fontsize=5.5, fontweight="bold", color="white", ha="center", va="center", zorder=11)

    # 12. 4x 臂根 AO3400 + SS34 功率驱动区
    for idx, (name, role, cx, cy) in enumerate(MOTORS):
        mx, my = cx * 0.69, cy * 0.69
        ax.add_patch(Circle((mx, my), 3.2, facecolor="#F59E0B", alpha=0.65, edgecolor="#FEF3C7", linewidth=0.9, zorder=8))
        ax.text(mx, my, "MOS\nSS34", fontsize=5.2, fontweight="bold", color="#0F172A", ha="center", va="center", zorder=11)

    # 13. 磁力计与升压距离标注线 (~35.9 mm >= 20mm) + ESP32 排母轮廓说明
    mag_boost_dist = math.hypot(18.2 - 0.0, 12.5 - (-18.5))
    ax.annotate(
        "", xy=(18.2, 12.5), xytext=(0.0, -18.5),
        arrowprops=dict(arrowstyle="<->", color="#FDE047", lw=1.2, ls="--"),
        zorder=9,
    )
    ax.text(12.2, -4.5, f"{mag_boost_dist:.1f} mm\n(>=20mm Mag)", fontsize=6.0, fontweight="bold",
            color="#FEF08A", ha="center", va="center",
            bbox=dict(boxstyle="round,pad=0.16", fc="#1E293B", ec="#FDE047", alpha=0.88), zorder=12)
    ax.text(0.0, 14.5, "ESP32-S3-N16R8 (25.5x52.5)\non 2.54mm Female Headers", fontsize=6.0, fontweight="bold",
            color="#FEF08A", ha="center", va="center",
            bbox=dict(boxstyle="round,pad=0.15", fc="#0F172A", ec="#FACC15", alpha=0.80), zorder=12)

    # 14. 机头方向箭头 (FRD Body Frame)
    ax.annotate(
        "FRONT (+X_body / +Y_pcb)", xy=(0.0, 45.0), xytext=(0.0, 33.0),
        arrowprops=dict(arrowstyle="->,head_width=0.4,head_length=0.5", color="#DC2626", lw=2.2),
        fontsize=9.0, fontweight="bold", color="#DC2626", ha="center", va="bottom", zorder=12
    )
    ax.annotate(
        "+Y_body (Right)", xy=(43.5, 0.0), xytext=(29.0, 0.0),
        arrowprops=dict(arrowstyle="->,head_width=0.3,head_length=0.4", color="#0284C7", lw=1.6),
        fontsize=7.5, fontweight="bold", color="#0284C7", ha="left", va="center", zorder=12
    )

    # 15. 尺寸与关键参数图例框 (置于下方空白区, 不遮挡 M3/M2 电机环)
    summary = (
        f"v9 Frame-PCB Spec (EasyEDA Ready)  |  "
        f"WB: {WHEELBASE:.1f} mm (D={D:.2f} mm)  |  BBox: 98.60 x 98.60 mm (<=100mm Free Tier)\n"
        f"Island: {CTR_W:.0f}x{CTR_H:.0f} mm (R{CTR_RAD:.0f}, +/-3.75mm ESP32 Y-margin)  |  "
        f"Arms: {ARM_W:.0f} mm + R{FILLET_R:.0f} Fillets  |  Motors: 4x phi8.7 / OD phi14.6\n"
        f"55mm Prop Clearance: Island +1.37 mm, ESP32 +5.72 mm  |  "
        f"Battery Slots: 2x 2.5x14 mm @ x=+/-{SLOT_X:.2f} (3.0mm wall)  |  DXF: BOARD + CUTOUT"
    )
    ax.text(
        0.0, -59.5, summary, fontsize=7.0, family="monospace",
        color="#0F172A", ha="center", va="top",
        bbox=dict(boxstyle="round,pad=0.38", fc="white", ec="#475569", alpha=0.96),
        zorder=13,
    )

    ax.set_xlim(-60, 60)
    ax.set_ylim(-69, 60)
    ax.set_aspect("equal")
    ax.grid(True, linestyle=":", linewidth=0.5, color="#CBD5E1", zorder=0)
    ax.set_xlabel("PCB X (mm)  [+Y_body Right]", fontsize=9)
    ax.set_ylabel("PCB Y (mm)  [+X_body Front]", fontsize=9)
    ax.set_title(f"Lightweight Quadcopter Frame-PCB v9 — Layout & Clearance Preview ({WHEELBASE:.1f}mm WB / 48x60 Island / 8520 / 55mm Props)",
                 fontsize=10.2, fontweight="bold", pad=10)

    os.makedirs(os.path.dirname(os.path.abspath(png_path)), exist_ok=True)
    plt.tight_layout()
    plt.savefig(png_path, dpi=180)
    plt.close(fig)
    print(f"written preview: {png_path}")


def main():
    parser = argparse.ArgumentParser(description="Generate v9 quadcopter frame-PCB DXF (EasyEDA ready).")
    parser.add_argument("--out", default=None, help="Output DXF path (default: board_outline_v9.dxf beside script)")
    parser.add_argument("--preview", default=None, help="Optional annotated PNG preview output path")
    args = parser.parse_args()

    script_dir = os.path.dirname(os.path.abspath(__file__))
    dxf_path = args.out or os.path.join(script_dir, "board_outline_v9.dxf")

    ctr, board_outer, board_net, motor_circles, strap_slots = build_geometry()
    n_ext, n_slots = write_dxf(dxf_path, board_outer, motor_circles, strap_slots)
    print_metrics(ctr, board_outer, board_net, strap_slots, n_ext, n_slots)
    print(f"written DXF    : {dxf_path}")

    if args.preview:
        render_preview(args.preview, board_outer, motor_circles, strap_slots)


if __name__ == "__main__":
    main()
