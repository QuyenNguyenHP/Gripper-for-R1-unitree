"""
Gripper SO101 cắm thẳng vào cổ tay R1 bằng cổ có gân (bản v4, thay cho khung ôm v3).

Nắm tay R1 gốc có một cổ trụ 5 gân cắm vào đầu cẳng tay. Vỏ đầu cẳng tay là 2 nửa
có gân răng lược ăn vào rãnh của cổ, kẹp lại bằng vít. Ở đầu cổ có 2 vít lục giác.
Script này dựng một chi tiết thay nắm tay:
    cổ có gân (giống cổ nắm tay gốc)  +  mặt bích vai  +  đế bắt follower SO101.
Mũi kẹp của SO101 nằm đúng trên trục cẳng tay (trục X của link wrist_roll).

Hệ toạ độ: hệ link right_wrist_roll_link của R1 (mm). Trục tay = trục X.

Số đo:
  - Từ người dùng (thước kẹp): 5 gân, gân dày 3 mm, rãnh rộng 2 mm, bước 5 mm.
  - Từ STL của URDF (cổ được vẽ dạng trụ trơn): Ø24.0, tâm (y, z) = (-2.41, 0.53),
    đầu cổ ở x = 42, vai nắm tay ở x = 69.
  - Ước lượng: độ sâu rãnh, vị trí và cỡ 2 vít đầu cổ (từ ảnh).
Chỉnh các tham số trong phần THAM SỐ rồi chạy lại.
"""
import os, sys
import numpy as np
import trimesh
import manifold3d as m3d
from trimesh.intersections import mesh_plane

sys.stdout.reconfigure(encoding="utf-8")
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "output", "v4_spigot")
os.makedirs(OUT, exist_ok=True)

# ================= THAM SỐ =================
# --- cổ có gân (đo / ước lượng) ---
SPIGOT_YZ = (-2.41, 0.53)   # tâm cổ trong hệ link (từ STL)
SPIGOT_END_X = 42.0         # mặt đầu cổ (phía cẳng tay)
SHOULDER_X = 69.0           # vai, nơi cổ mọc ra khỏi nắm tay
RIB_D = 24.0                # đường kính đỉnh gân (STL: 24.0, nên đo lại bằng thước kẹp)
GROOVE_DEPTH = 1.7          # chiều cao gân (đo) -> đáy rãnh Ø20.6
N_RIBS = 5
RIB_T = 3.0                 # gân dày 3 mm (đo)
PITCH = 5.0                 # bước gân (đo)
EDGE_CHAMFER = 0.4          # vát mép gân

# --- 2 vít ở đầu cổ (ƯỚC LƯỢNG từ ảnh: M4, cách nhau ~7.6 mm theo phương Z) ---
END_SCREW_SPACING = 7.6
END_SCREW_PILOT_D = 3.4     # M4 tự ren vào nhựa; dùng 5.6 nếu muốn ép tán nhiệt M4
END_SCREW_DEPTH = 10.0

# --- mặt bích vai ---
FLANGE_SECTION_X = 70.5     # lấy biên dạng nắm tay tại đây (ngay trong miệng vỏ cẳng tay)
FLANGE_INSET = 0.3          # thu nhỏ biên dạng cho có khe hở
FLANGE_FRONT_X = 76.0       # mặt trước mặt bích

# --- đế follower SO101 ---
BOSS_D, BOSS_T = 27.0, 3.0  # đĩa đỡ follower
HORN_CENTER_F = (0.0, -0.22)
HORN_HOLE_OFF = 4.95
TIP_F = (-8.5, 0.0, 102.0)  # mũi hàm cố định trong hệ follower
TIP_SHIFT_Z = 0.0
M3_PILOT_D, M3_PILOT_DEPTH = 2.6, 8.0
SEG = 96

# ================= tiện ích =================
def cyl(h, d, z0=0.0, seg=SEG):
    return m3d.Manifold.cylinder(h, d / 2, d / 2, seg).translate((0, 0, z0))

def along_x(man, y, z):
    """Đặt vật dựng theo +Z thành theo +X, rồi dời tới (y, z)."""
    return man.rotate((0, 90, 0)).translate((0, y, z))

def to_tm(man):
    mesh = man.to_mesh()
    return trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts), process=False)

def from_tm(tm):
    return m3d.Manifold(m3d.Mesh(vert_properties=np.asarray(tm.vertices, np.float32),
                                 tri_verts=np.asarray(tm.faces, np.uint32)))

def save(man, name):
    tm = to_tm(man)
    tm.export(os.path.join(OUT, name))
    print(f"  {name:40s} watertight={tm.is_watertight}  size={np.round(tm.extents, 1).tolist()} mm  "
          f"vol={tm.volume/1000:.1f} cm3")
    return tm

def hull2d(p):
    p = sorted(map(tuple, p))
    def half(pts):
        h = []
        for q in pts:
            while len(h) >= 2 and ((h[-1][0] - h[-2][0]) * (q[1] - h[-2][1])
                                   - (h[-1][1] - h[-2][1]) * (q[0] - h[-2][0])) <= 0:
                h.pop()
            h.append(q)
        return h
    lo, up = half(p), half(p[::-1])
    return lo[:-1] + up[:-1]

def ribbed_spigot(rib_d, x0, x1):
    """Cổ có gân từ x0 (đầu) tới x1 (vai). Gân đầu tiên nằm sát mặt đầu."""
    L = x1 - x0
    root_d = rib_d - 2 * GROOVE_DEPTH
    s = cyl(L, root_d)
    for i in range(N_RIBS):
        z0 = i * PITCH
        if z0 >= L:
            break
        h = min(RIB_T, L - z0)
        c = EDGE_CHAMFER
        rib = (m3d.Manifold.cylinder(c, rib_d / 2 - c, rib_d / 2, SEG).translate((0, 0, z0))
               + cyl(h - 2 * c, rib_d, z0 + c)
               + m3d.Manifold.cylinder(c, rib_d / 2, rib_d / 2 - c, SEG).translate((0, 0, z0 + h - c)))
        s += rib
    # lỗ 2 vít ở mặt đầu (trục lỗ // trục cổ), cách nhau theo phương Z của link
    for sz in (-1, 1):
        s -= cyl(END_SCREW_DEPTH, END_SCREW_PILOT_D, -0.01, seg=32).translate(
            (-sz * END_SCREW_SPACING / 2, 0, 0))   # sau rotate: -x local -> +z link
    return along_x(s, *SPIGOT_YZ).translate((x0, 0, 0))

# ================= biên dạng vai từ STL nắm tay =================
hand = trimesh.load(os.path.join(HERE, "right_wrist_roll_link.STL"))
hand.apply_scale(1000.0)
def section_loops(mesh, x):
    """Ghép các đoạn cắt tại mặt phẳng x thành các vòng kín (y, z)."""
    segs = mesh_plane(mesh, [1, 0, 0], [x, 0, 0])[:, :, 1:3]
    key = lambda p: (round(p[0], 3), round(p[1], 3))
    adj = {}
    for a, b in segs:
        adj.setdefault(key(a), []).append(key(b)); adj.setdefault(key(b), []).append(key(a))
    seen, loops = set(), []
    for start in adj:
        if start in seen:
            continue
        loop, prev, cur = [start], None, start
        seen.add(start)
        while True:
            nxt = [n for n in adj[cur] if n != prev and n not in seen]
            if not nxt:
                break
            prev, cur = cur, nxt[0]; seen.add(cur); loop.append(cur)
        loops.append(np.array(loop))
    return loops

def contains(poly, p):
    y, z = poly[:, 0], poly[:, 1]; yn, zn = np.roll(y, -1), np.roll(z, -1)
    cross = ((z > p[1]) != (zn > p[1])) & (p[0] < (yn - y) * (p[1] - z) / (zn - z + 1e-12) + y)
    return cross.sum() % 2 == 1

# vòng biên của cổ nắm tay = vòng kín bao tâm cổ, diện tích nhỏ nhất (vỏ cẳng tay là vòng hở / lớn hơn)
loops = [l for l in section_loops(hand, FLANGE_SECTION_X) if len(l) > 10 and contains(l, SPIGOT_YZ)]
area = lambda l: 0.5 * abs(np.dot(l[:, 0], np.roll(l[:, 1], 1)) - np.dot(l[:, 1], np.roll(l[:, 0], 1)))
neck = min(loops, key=area)
hull = np.array(hull2d(neck))
cs = m3d.CrossSection([hull.tolist()]).offset(-FLANGE_INSET, m3d.JoinType.Round)
# extrude theo +Z rồi đổi trục (y, z, h) -> (x = h, y, z) để giữ đúng (y, z) của link
def flange_plate(thick):
    mesh = m3d.Manifold.extrude(cs, thick).to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    v = np.c_[v[:, 2] + SHOULDER_X, v[:, 0], v[:, 1]]      # (y,z,h) -> (x=h, y, z)
    return from_tm(trimesh.Trimesh(v, np.asarray(mesh.tri_verts), process=False))
flange = flange_plate(FLANGE_FRONT_X - SHOULDER_X)
print(f"Biên dạng vai tại x={FLANGE_SECTION_X}: y {hull[:,0].min():.1f}..{hull[:,0].max():.1f}, "
      f"z {hull[:,1].min():.1f}..{hull[:,1].max():.1f}")

# ================= vị trí follower SO101 =================
X_BASE = FLANGE_FRONT_X + BOSS_T
R = np.array([[0, 0, 1], [0, -1, 0], [1, 0, 0]], float)     # z_f->+X, x_f->+Z, y_f->-Y
t = np.array([X_BASE, TIP_F[1], TIP_SHIFT_Z - TIP_F[0]])
T_F2L = np.eye(4); T_F2L[:3, :3] = R; T_F2L[:3, 3] = t
f2l = lambda p: R @ np.asarray(p, float) + t
hc = f2l((*HORN_CENTER_F, 0))

boss = along_x(cyl(BOSS_T + 0.5, BOSS_D), hc[1], hc[2]).translate((FLANGE_FRONT_X - 0.5, 0, 0))

part = ribbed_spigot(RIB_D, SPIGOT_END_X, SHOULDER_X + 0.5) + flange + boss
for sx in (-1, 1):
    for sy in (-1, 1):
        c = f2l((HORN_CENTER_F[0] + sx * HORN_HOLE_OFF, HORN_CENTER_F[1] + sy * HORN_HOLE_OFF, 0))
        part -= along_x(cyl(M3_PILOT_DEPTH + 0.1, M3_PILOT_D, seg=32), c[1], c[2]).translate(
            (X_BASE - M3_PILOT_DEPTH, 0, 0))

# ================= mẫu thử độ khít: chỉ cổ + đĩa mỏng, 3 cỡ đường kính =================
tests = []
for i, dd in enumerate((-0.4, 0.0, 0.4)):
    d = RIB_D + dd
    sp = ribbed_spigot(d, SPIGOT_END_X, SHOULDER_X + 0.5)
    disc = flange_plate(2.5)
    # khắc số khe nhỏ trên đĩa để phân biệt: i+1 rãnh
    for k in range(i + 1):
        disc -= along_x(cyl(1.0, 2.0, seg=16), SPIGOT_YZ[0] - 14, SPIGOT_YZ[1] - 4 + 4 * k).translate((SHOULDER_X + 1.6, 0, 0))
    tests.append((d, sp + disc))

# ================= xuất =================
fol = trimesh.load(os.path.join(HERE, "SO101", "wrist_roll_follower_so101_v1.stl"))
fol.apply_scale(1000.0); fol.apply_transform(T_F2L)
print("Xuất file vào output/v4_spigot:")
pt = save(part, "r1_spigot_mount.stl")
save(part + from_tm(fol), "r1_spigot_mount_with_so101_jaw_onepiece.stl")
for i, (d, m) in enumerate(tests):
    save(m, f"fit_test_spigot_{i+1}_D{d:.1f}.stl")

# xem trước: cánh tay (bỏ nắm tay, giữ x < SHOULDER_X) + chi tiết + follower
keep = hand.vertices[hand.faces].mean(axis=1)[:, 0] < SHOULDER_X - 0.5
arm = trimesh.Trimesh(hand.vertices, hand.faces[keep], process=False)
trimesh.util.concatenate([arm, pt, fol]).export(os.path.join(OUT, "preview_assembly.stl"))
tip = f2l(TIP_F)
print(f"\nMũi hàm cố định (link): X={tip[0]:.1f} Y={tip[1]:.2f} Z={tip[2]:.2f}  (trục tay Y=0, Z=0)")
print(f"Đáy rãnh Ø{RIB_D - 2*GROOVE_DEPTH:.1f}, gân {N_RIBS}×{RIB_T} mm, bước {PITCH} mm, "
      f"cổ dài {SHOULDER_X - SPIGOT_END_X:.0f} mm")
