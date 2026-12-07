"""
Gripper SO101 đồng trục với cánh tay Unitree R1 — script tham số (Python + manifold3d + trimesh).

Ý tưởng
  - Bàn tay R1 (right_wrist_roll_link.STL) là nắm đấm có lỗ trụ xuyên Ø30 theo trục Z của link.
  - Một KHUNG CHỮ U ôm nắm tay:
      * tấm trên + tay cầm Ø29.2 (cắm vào lỗ) + tấm trước (đứng trước đốt ngón tay) -> in liền 1 khối
      * tấm dưới (rời) siết bằng 1 bu lông M5 vào tay cầm + 2 vít M4 vào chân tấm trước
  - Gripper SO101 (wrist_roll_follower_so101_v1 + STS3215 + moving_jaw) bắt vào mặt trước tấm trước,
    hướng theo +X (dọc cẳng tay). Điểm 2 mũi kẹp chạm nhau nằm ĐÚNG trên trục cánh tay (trục X của link,
    tức trục khớp wrist roll), nên khi xoay cổ tay mũi kẹp chỉ xoay tại chỗ.
  - Hàm kẹp mở lên/xuống: hàm cố định ở dưới, hàm di động (motor) ở trên.

Hệ tọa độ: hệ link right_wrist_roll_link của R1, đơn vị mm.
Chạy:  python make_r1_gripper.py      -> kết quả trong output/
"""
import os, sys
import numpy as np
import trimesh
import manifold3d as m3d

sys.stdout.reconfigure(encoding="utf-8")
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "output")
os.makedirs(OUT, exist_ok=True)

# ================= SỐ ĐO TAY R1 (từ STL) =================
HOLE_XY = (110.53, 15.01)   # tâm lỗ nắm tay (trục lỗ // Z)
FIST_TOP = 34.4             # mặt trên nắm tay (phía ngón cái) quanh khu vực khung
FIST_BOT = -31.1            # mặt dưới (phía ngón út)
FIST_FRONT = 142.7          # điểm xa nhất phía trước (đốt ngón tay)
ARM_AXIS_YZ = (0.0, 0.0)    # trục cánh tay = trục X của link (trục khớp wrist roll)

# ================= SỐ ĐO SO101 follower (hệ follower) =================
# mặt lắp horn z_f=0; 4 lỗ M3 tại (±4.95, -0.22±4.95); hàm cố định chạy theo +z_f
HORN_CENTER_F = (0.0, -0.22)
HORN_HOLE_OFF = 4.95
TIP_F = (-8.5, 0.0, 102.0)  # điểm mũi hàm cố định (mặt kẹp trong, gần đầu mũi)

# ================= THAM SỐ THIẾT KẾ =================
HANDLE_D = 29.2       # chỉnh theo kết quả test plug
CLAMP_GAP = 2.5       # tay cầm ngắn hơn nắm tay -> tấm dưới ép chặt được
TIP_CHAMFER = 1.2
PLATE_T = 6.0         # tấm trên / tấm dưới
FRONT_GAP = 2.5       # khe giữa đốt ngón tay và tấm trước
FRONT_T = 10.0        # dày tấm trước (đủ cho vít M3 bắt gripper và vít M4 ở chân)
FRONT_HALF_W = 25.0   # nửa bề rộng tấm trước (theo Y)
COLLAR_R = 19.0       # bán kính phần tấm bao quanh lỗ
TIP_SHIFT_Z = 0.0     # dịch điểm mũi kẹp lên/xuống so với trục (0 = đúng trục)

# --- khuôn ôm nắm tay ---
GRID = 0.75           # độ mịn bản đồ độ cao (mm)
CLEAR_Z = 0.4         # khe hở theo phương đứng giữa khuôn và tay
CLEAR_XY = 0.8        # khe hở ngang (bù sai số lưới STL)
TOP_X0 = 90.0         # mép sau tấm trên
TOP_Y0, TOP_Y1 = -27.0, 43.0   # bề ngang tấm trên (ôm cả 2 bên hông nắm tay)
TOP_LIP_Z = 16.0      # vành ôm của khung trên xuống tới z này
BOT_LIP_Z = -16.0     # vành ôm của tấm dưới lên tới z này
FRONT_X0 = 126.0      # tấm trước kéo về sau tới đây rồi khoét theo đốt ngón tay
# --- đuôi + yên ôm cẳng tay + đai ---
SADDLE_X0, SADDLE_X1 = 45.0, 65.0   # yên đặt trên đoạn cẳng tay này
SADDLE_R = 40.4       # bán kính ngoài của yên (= mặt trên khung, để in úp được)
TAIL_HALF_W = 12.0
TAIL_Z0 = 20.0
STRAP_W = 14.0        # rãnh cho đai cổ dê / dây velcro rộng ≤ 13 mm
STRAP_DEPTH = 1.5

M3_PILOT_D, M3_PILOT_DEPTH = 2.6, 8.0     # vít M3 tự ren bắt follower
M4_PILOT_D, M4_PILOT_DEPTH = 3.4, 14.0    # vít M4 tự ren ở chân tấm trước
M4_CLEAR_D, M4_HEAD_D, M4_HEAD_T = 4.5, 8.0, 3.0
M4_Y = 15.0
M5_CLEAR = 5.5
M5_NUT_AF, M5_NUT_T = 8.4, 4.6
NUT_SLOT_FROM_END = 15.0
BOLT_HOLE_DEPTH = 32.0
M5_HEAD_D, M5_HEAD_T = 9.5, 3.0
SEG = 128

# ================= tiện ích =================
def cyl(h, d, z0=0.0, d2=None, seg=SEG):
    return m3d.Manifold.cylinder(h, d / 2, (d2 if d2 is not None else d) / 2, seg).translate((0, 0, z0))

def box(x0, x1, y0, y1, z0, z1):
    return m3d.Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))

def hex_prism(af, h, z0):
    r = af / np.sqrt(3)
    pts = [(r * np.cos(np.pi / 3 * i), r * np.sin(np.pi / 3 * i)) for i in range(6)]
    return m3d.Manifold.extrude(m3d.CrossSection([pts]), h).translate((0, 0, z0))

def to_tm(man):
    mesh = man.to_mesh()
    return trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts), process=False)

def from_tm(tm):
    man = m3d.Manifold(m3d.Mesh(vert_properties=np.asarray(tm.vertices, np.float32),
                                tri_verts=np.asarray(tm.faces, np.uint32)))
    assert man.status() == m3d.Error.NoError, man.status()
    return man

def save(man, name):
    tm = to_tm(man)
    tm.export(os.path.join(OUT, name))
    print(f"  {name:42s} watertight={tm.is_watertight}  size={np.round(tm.extents, 1).tolist()} mm  "
          f"vol={tm.volume/1000:.1f} cm3")
    return tm

# ================= vị trí gripper =================
X_PLATE_IN = FIST_FRONT + FRONT_GAP
X_BASE = X_PLATE_IN + FRONT_T          # mặt lắp horn của follower nằm ở đây
# ma trận follower -> link: z_f -> +X, x_f -> +Z (hàm di động lên trên), y_f -> -Y
R = np.array([[0, 0, 1],
              [0, -1, 0],
              [1, 0, 0]], float)
t = np.array([X_BASE, ARM_AXIS_YZ[0] + TIP_F[1], ARM_AXIS_YZ[1] + TIP_SHIFT_Z - TIP_F[0]])
T_F2L = np.eye(4); T_F2L[:3, :3] = R; T_F2L[:3, 3] = t
def f2l(p): return R @ np.asarray(p, float) + t
TIP_LINK = f2l(TIP_F)

# ================= BẢN ĐỒ ĐỘ CAO NẮM TAY (để làm khuôn ôm) =================
# Khung trên lắp từ trên xuống (-Z), tấm dưới lắp từ dưới lên (+Z). Mặt trong của chúng
# được khoét theo đúng độ cao bề mặt tay R1 tại từng điểm (x, y) -> khuôn ôm khóa xoay.
hand_tm = trimesh.load(os.path.join(HERE, "right_wrist_roll_link.STL")); hand_tm.apply_scale(1000.0)
GX0, GX1, GY0, GY1 = 30.0, 165.0, -55.0, 65.0
gx = np.arange(GX0, GX1 + GRID, GRID); gy = np.arange(GY0, GY1 + GRID, GRID)
pts = np.vstack([hand_tm.vertices, trimesh.sample.sample_surface(hand_tm, 900000, seed=1)[0]])
ix = np.clip(np.round((pts[:, 0] - GX0) / GRID).astype(int), 0, len(gx) - 1)
iy = np.clip(np.round((pts[:, 1] - GY0) / GRID).astype(int), 0, len(gy) - 1)
HMAX = np.full((len(gx), len(gy)), -np.inf); np.maximum.at(HMAX, (ix, iy), pts[:, 2])
HMIN = np.full((len(gx), len(gy)), np.inf); np.minimum.at(HMIN, (ix, iy), pts[:, 2])

def dilate(a, r_mm, op):
    """lan rộng bản đồ ra xung quanh r_mm (khe hở ngang, bù sai số lưới)"""
    n = int(np.ceil(r_mm / GRID)); out = a.copy()
    for dx in range(-n, n + 1):
        for dy in range(-n, n + 1):
            if dx * dx + dy * dy <= n * n:
                out = op(out, np.roll(np.roll(a, dx, 0), dy, 1))
    return out

HMAX = dilate(HMAX, CLEAR_XY, np.maximum) + CLEAR_Z
HMIN = dilate(HMIN, CLEAR_XY, np.minimum) - CLEAR_Z
GXX, GYY = np.meshgrid(gx, gy, indexing="ij")
in_hole = np.hypot(GXX - HOLE_XY[0], GYY - HOLE_XY[1]) < HANDLE_D / 2 + 2.5
HMAX[in_hole] = FIST_TOP        # quanh lỗ: mặt phẳng tựa, tay cầm đi xuyên qua
HMIN[in_hole] = FIST_BOT - 0.3   # lõm 0.3 mm, tránh mặt trùng nhau
ZLO, ZHI = -80.0, 80.0
HMAX = np.where(np.isfinite(HMAX), HMAX, ZLO + 1)
HMIN = np.where(np.isfinite(HMIN), HMIN, ZHI - 1)

def heightfield(H, z_base):
    """khối đặc: đáy phẳng z_base, mặt trên theo H(x,y) (H là giá trị tại nút lưới)"""
    nx, ny = H.shape
    idx = np.arange(nx * ny).reshape(nx, ny)
    top = np.c_[GXX.ravel(), GYY.ravel(), H.ravel()]
    bot = np.c_[GXX.ravel(), GYY.ravel(), np.full(nx * ny, z_base)]
    V = np.vstack([top, bot]); N = nx * ny
    a, b, c, d = idx[:-1, :-1].ravel(), idx[1:, :-1].ravel(), idx[1:, 1:].ravel(), idx[:-1, 1:].ravel()
    F = [np.c_[a, b, c], np.c_[a, c, d], np.c_[a + N, c + N, b + N], np.c_[a + N, d + N, c + N]]
    ring = np.r_[idx[:, 0], idx[-1, 1:], idx[-2::-1, -1], idx[0, -2:0:-1]]   # biên, ngược chiều kim đồng hồ
    r2 = np.roll(ring, -1)
    F += [np.c_[ring, ring + N, r2], np.c_[r2, ring + N, r2 + N]]
    F = np.vstack(F)
    tm = trimesh.Trimesh(V, F, process=False)
    if tm.volume < 0: tm.invert()
    return from_tm(tm)

# "khối cấm" cho khung trên: mọi thứ nằm dưới bề mặt tay (đã cộng khe hở)
ENV_TOP = heightfield(HMAX, ZLO)
# khối cấm cho tấm dưới: mọi thứ nằm trên mặt dưới tay -> dựng bằng -HMIN rồi lật trục Z
ENV_BOT = heightfield(-HMIN, -ZHI).mirror((0, 0, 1))

# ================= KHUNG TRÊN (tấm trên + vành ôm + tấm trước + đuôi + yên cổ tay + tay cầm) =================
hx, hy = HOLE_XY
z_top1 = FIST_TOP + PLATE_T
footprint = (m3d.CrossSection.circle(COLLAR_R, SEG).translate((hx, hy))
             + m3d.CrossSection.square((X_BASE - 1.0 - TOP_X0, TOP_Y1 - TOP_Y0)).translate((TOP_X0, TOP_Y0))).hull()
top_raw = m3d.Manifold.extrude(footprint, z_top1 - TOP_LIP_Z).translate((0, 0, TOP_LIP_Z))
front_raw = box(FRONT_X0, X_BASE, -FRONT_HALF_W, FRONT_HALF_W, FIST_BOT, z_top1)

# đuôi nối tấm trên về yên cổ tay
tail_raw = box(SADDLE_X0 + 4, TOP_X0 + 6, -TAIL_HALF_W, TAIL_HALF_W, TAIL_Z0, z_top1)
# yên ôm nửa trên cẳng tay (ngoài là trụ tròn quanh trục tay để đai ôm đều)
saddle_raw = (cyl(SADDLE_X1 - SADDLE_X0, 2 * SADDLE_R).rotate((0, 90, 0)).translate((SADDLE_X0, 0, 0))
              ^ box(SADDLE_X0, SADDLE_X1, -SADDLE_R, SADDLE_R, 0, SADDLE_R))
# rãnh đai (đai cổ dê / velcro) quanh yên
xs_mid = (SADDLE_X0 + SADDLE_X1) / 2
strap_groove = (cyl(STRAP_W, 2 * SADDLE_R + 2).rotate((0, 90, 0))
                - cyl(STRAP_W, 2 * (SADDLE_R - STRAP_DEPTH)).rotate((0, 90, 0))).translate((xs_mid - STRAP_W / 2, 0, 0))

upper = (top_raw + front_raw + tail_raw + saddle_raw) - ENV_TOP - strap_groove

z_tip = FIST_BOT + CLAMP_GAP
handle = (cyl(FIST_TOP - z_tip - TIP_CHAMFER + 0.5, HANDLE_D, z_tip + TIP_CHAMFER)
          + cyl(TIP_CHAMFER, HANDLE_D - 2 * TIP_CHAMFER, z_tip, d2=HANDLE_D)).translate((hx, hy, 0))
bracket = upper + handle

# lỗ bu lông M5 + rãnh đai ốc ngang trong tay cầm (rãnh mở về phía -X, nằm trong lỗ khi lắp)
bracket -= cyl(BOLT_HOLE_DEPTH, M5_CLEAR, z_tip - 0.1, seg=48).translate((hx, hy, 0))
z_nut = z_tip + NUT_SLOT_FROM_END
bracket -= (hex_prism(M5_NUT_AF, M5_NUT_T, z_nut).rotate((0, 0, 30))
            + box(-HANDLE_D, 0, -M5_NUT_AF / 2, M5_NUT_AF / 2, z_nut, z_nut + M5_NUT_T)).translate((hx, hy, 0))

# 4 lỗ M3 bắt follower (khoan theo -X từ mặt trước tấm trước)
for sx in (-1, 1):
    for sy in (-1, 1):
        c = f2l((HORN_CENTER_F[0] + sx * HORN_HOLE_OFF, HORN_CENTER_F[1] + sy * HORN_HOLE_OFF, 0))
        bracket -= cyl(M3_PILOT_DEPTH + 0.1, M3_PILOT_D, 0, seg=32).rotate((0, -90, 0)) \
            .translate((c[0] + 0.05, c[1], c[2]))

# 2 lỗ M4 ở chân tấm trước (khoan lên +Z)
x_m4 = (X_PLATE_IN + X_BASE) / 2
for sy in (-1, 1):
    bracket -= cyl(M4_PILOT_DEPTH, M4_PILOT_D, FIST_BOT - 0.1, seg=32).translate((x_m4, sy * M4_Y, 0))

# ================= TẤM DƯỚI (rời, mặt trong ôm theo đáy nắm tay) =================
zb = FIST_BOT - PLATE_T
bottom_raw = (m3d.Manifold.extrude(footprint, PLATE_T).translate((0, 0, zb))
              + (m3d.Manifold.extrude(footprint, BOT_LIP_Z - FIST_BOT).translate((0, 0, FIST_BOT))
                 ^ box(TOP_X0 - 5, FRONT_X0 - 1.0, -100, 100, FIST_BOT - 1, BOT_LIP_Z)))
bottom = bottom_raw - ENV_BOT
bottom -= cyl(PLATE_T + 0.2, M5_CLEAR, zb - 0.1, seg=48).translate((hx, hy, 0))
bottom -= cyl(M5_HEAD_T + 0.1, M5_HEAD_D, zb - 0.1, seg=48).translate((hx, hy, 0))
for sy in (-1, 1):
    bottom -= cyl(PLATE_T + 0.2, M4_CLEAR_D, zb - 0.1, seg=32).translate((x_m4, sy * M4_Y, 0))
    bottom -= cyl(M4_HEAD_T + 0.1, M4_HEAD_D, zb - 0.1, seg=32).translate((x_m4, sy * M4_Y, 0))

# ================= TEST PLUG (in trước để chọn HANDLE_D) =================
plug = cyl(3, 36, 0)
z = 3
for d in (29.6, 29.2, 28.8):
    plug += cyl(8, d, z); z += 8

# ================= FOLLOWER SO101 đặt vào vị trí =================
fol_tm = trimesh.load(os.path.join(HERE, "SO101", "wrist_roll_follower_so101_v1.stl"))
fol_tm.apply_scale(1000.0)
fol_tm.apply_transform(T_F2L)
follower = from_tm(fol_tm)

# ================= XUẤT =================
for f in os.listdir(OUT):
    if f.endswith(".stl"):
        os.remove(os.path.join(OUT, f))
print("Xuất file:")
bt = save(bracket, "r1_u_bracket.stl")
save(bottom, "r1_u_bottom_plate.stl")
save(bracket + follower, "r1_u_bracket_with_so101_jaw_onepiece.stl")
save(plug, "r1_fit_test_plug.stl")

hand = hand_tm
trimesh.util.concatenate([hand, bt, to_tm(bottom), fol_tm]).export(os.path.join(OUT, "assembly_preview.stl"))
print("  assembly_preview.stl (chỉ để xem, không in)")

# ================= KIỂM TRA =================
print(f"\nMũi hàm cố định (link): X={TIP_LINK[0]:.1f}  Y={TIP_LINK[1]:.2f}  Z={TIP_LINK[2]:.2f}   (trục tay: Y=0, Z=0)")
print(f"Mặt lắp gripper X={X_BASE:.1f}; mũi kẹp cách mặt trước nắm tay {TIP_LINK[0] - FIST_FRONT:.0f} mm")
hv = hand.vertices
fb = fol_tm.bounds
inside = ((hv[:, 0] > fb[0][0]) & (hv[:, 1] > fb[0][1]) & (hv[:, 1] < fb[1][1])
          & (hv[:, 2] > fb[0][2]) & (hv[:, 2] < fb[1][2]))
print(f"Đỉnh tay R1 trong hộp bao gripper: {inside.sum()}  (0 = không va chạm)")
print("Kiểm tra va chạm khuôn ôm + thử xoay: chạy python check_fit.py")
