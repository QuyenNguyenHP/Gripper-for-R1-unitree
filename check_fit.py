"""Kiểm tra: khung có lấn vào tay R1 không, và thử xoay khung quanh tay cầm để xem khuôn ôm có khóa không.
Chạy:  python check_fit.py   (sau khi chạy make_r1_gripper.py)"""
import sys, numpy as np, trimesh, manifold3d as m3d
from matplotlib.path import Path
sys.stdout.reconfigure(encoding="utf-8")
import os
root = os.path.dirname(os.path.abspath(__file__))
hand = trimesh.load(root + "/right_wrist_roll_link.STL"); hand.apply_scale(1000)
P = np.vstack([hand.vertices, trimesh.sample.sample_surface(hand, 400000, seed=3)[0]])
def load_man(f):
    tm = trimesh.load(root + "/output/" + f)
    return m3d.Manifold(m3d.Mesh(vert_properties=np.asarray(tm.vertices, np.float32), tri_verts=np.asarray(tm.faces, np.uint32))), tm
def count_inside(man, pts, margin=0.2):
    lo, hi = man.bounding_box()[:3], man.bounding_box()[3:]
    sel = pts[np.all((pts > np.array(lo) - 1) & (pts < np.array(hi) + 1), axis=1)]
    n = 0
    for z in np.arange(lo[2], hi[2], 0.5):
        s = sel[np.abs(sel[:, 2] - z) < 0.25]
        if not len(s): continue
        polys = man.slice(z).to_polygons()
        if not polys: continue
        inside = np.zeros(len(s), bool)
        for poly in polys:
            inside ^= Path(np.asarray(poly)).contains_points(s[:, :2], radius=-margin)  # even-odd, margin vào trong
        n += inside.sum()
    return n
br, brtm = load_man("r1_u_bracket.stl")
bt, _ = load_man("r1_u_bottom_plate.stl")
for f in ["r1_u_bracket.stl", "r1_u_bottom_plate.stl", "r1_u_bracket_with_so101_jaw_onepiece.stl"]:
    print(f, "reload watertight:", trimesh.load(root + "/output/" + f).is_watertight)
print("Điểm tay R1 lọt vào khung trên:", count_inside(br, P))
print("Điểm tay R1 lọt vào tấm dưới:", count_inside(bt, P))
hx, hy = 110.53, 15.01
print("\nXoay khung trên quanh trục tay cầm:")
for a in [0.5, 1, 2, 3, -0.5, -1, -2, -3]:
    r = br.translate((-hx, -hy, 0)).rotate((0, 0, a)).translate((hx, hy, 0))
    print(f"  {a:+.1f}°  -> điểm tay bị lấn: {count_inside(r, P)}")
