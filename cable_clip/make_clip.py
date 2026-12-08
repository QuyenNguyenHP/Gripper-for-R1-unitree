#!/usr/bin/env python3
"""Kẹp cáp omega - xuất STL để in 3D (chỉ cần numpy).

Kích thước theo bản vẽ tay (mm):
  tổng dài 25, rộng 9, dày B=2, cáp C=Ø7, cao tổng 10, lỗ vít Ø4,
  tâm lỗ vít cách tâm 9.5 (giữ như bản D5).
Chạy: python3 make_clip.py  -> cable_clip_D7.stl
"""
import numpy as np

L, W, T = 25.0, 9.0, 2.0      # dài, rộng, dày
D = 7.0                       # đường kính cáp
H = 10.0                      # chiều cao tổng
HOLE = 4.0                    # lỗ vít
HX = 9.5                      # tâm lỗ vít cách tâm kẹp (cố định)
N = 64                        # số đoạn cho cung tròn

ri, ro = D / 2, D / 2 + T     # bán kính trong / ngoài vòm
zc = H - ro                   # tâm cung vòm (chân vòm thẳng tới đây)
assert zc >= ri, "H quá thấp cho cáp"
hx = HX
A = hx - HOLE / 2 - ro        # chân vòm -> mép lỗ (suy ra)
assert A > 0, "vòm chạm lỗ vít"
end = L / 2                   # mút kẹp
assert hx + HOLE / 2 < end, "lỗ vít chạm mép"


def prism(bottom, top):
    """Nối 2 vòng (n,3) thành mặt bên; trả về tam giác."""
    tris = []
    n = len(bottom)
    for i in range(n):
        j = (i + 1) % n
        tris += [(bottom[i], bottom[j], top[j]), (bottom[i], top[j], top[i])]
    return tris


def strip(a, b, closed=True):
    """Tam giác hóa dải giữa 2 đường cùng số điểm."""
    tris, n = [], len(a)
    for i in range(n if closed else n - 1):
        j = (i + 1) % n
        tris += [(a[i], a[j], b[j]), (a[i], b[j], b[i])]
    return tris


def foot(sign):
    """Tấm chân đế có lỗ, từ x=ri+T/2 (chồng vào vòm) tới mút bo tròn."""
    x0, cx = ri + 0.5, end - W / 2     # x0 nằm trong thành vòm để hợp khối
    # đa giác viền ngoài (lồi): chữ nhật + nửa tròn
    ang = np.linspace(-np.pi / 2, np.pi / 2, N)
    poly = [(x0, W / 2), (x0, -W / 2)] + [(cx + W / 2 * np.cos(a), W / 2 * np.sin(a)) for a in ang]
    poly = np.array(poly)
    th = np.linspace(0, 2 * np.pi, 4 * N, endpoint=False)
    outer, hole = [], []
    for t in th:
        d = np.array([np.cos(t), np.sin(t)])
        best = None
        for k in range(len(poly)):                 # tia từ tâm lỗ cắt viền
            p, q = poly[k], poly[(k + 1) % len(poly)]
            e = q - p
            M = np.array([d, -e]).T
            if abs(np.linalg.det(M)) < 1e-12:
                continue
            s, u = np.linalg.solve(M, p - np.array([hx, 0]))
            if s > 0 and -1e-9 <= u <= 1 + 1e-9 and (best is None or s < best):
                best = s
        outer.append((hx + best * d[0], best * d[1]))
        hole.append((hx + HOLE / 2 * d[0], HOLE / 2 * d[1]))
    mk = lambda pts, z: [(sign * x, y, z) for x, y in pts]
    ob, ot, hb, ht = mk(outer, 0), mk(outer, T), mk(hole, 0), mk(hole, T)
    tris = prism(ob, ot) + prism(ht, hb) + strip(ot, ht) + strip(hb, ob)
    if sign < 0:                                   # soi gương -> đảo chiều
        tris = [(a, c, b) for a, b, c in tris]
    return tris


def arch():
    """Vòm omega: hình chữ U đùn theo trục Y."""
    def path(r):
        legs = np.linspace(0, zc, N // 4, endpoint=False)
        left = [(-r, z) for z in legs]
        arc = [(r * np.cos(a), zc + r * np.sin(a)) for a in np.linspace(np.pi, 0, N)]
        right = [(r, z) for z in legs[::-1]]
        return left + arc + right
    out, inn = path(ro), path(ri)
    y0, y1 = -W / 2, W / 2
    P = lambda pts, y: [(x, y, z) for x, z in pts]
    oa, ob_, ia, ib = P(out, y0), P(out, y1), P(inn, y0), P(inn, y1)
    tris = strip(ob_, oa, False) + strip(ia, ib, False)   # mặt ngoài / trong
    tris += strip(oa, ia, False) + strip(ib, ob_, False)  # hai mặt đầu
    tris += [(oa[0], ia[0], ib[0]), (oa[0], ib[0], ob_[0])]          # đáy chân trái
    tris += [(oa[-1], ob_[-1], ib[-1]), (oa[-1], ib[-1], ia[-1])]    # đáy chân phải
    return [(a, c, b) for a, b, c in tris]                         # pháp tuyến ra ngoài


def check(tris, name):
    from collections import Counter
    key = lambda p: tuple(np.round(p, 6))
    edges = Counter()
    for t in tris:
        for i in range(3):
            edges[(key(t[i]), key(t[(i + 1) % 3]))] += 1
    bad = sum(1 for (a, b), c in edges.items() if c != 1 or edges.get((b, a), 0) != 1)
    vol = sum(np.dot(np.array(a), np.cross(b, c)) for a, b, c in tris) / 6
    print(f"{name}: {len(tris)} tam giác, cạnh lỗi {bad}, thể tích {vol:.1f} mm³")
    assert bad == 0 and vol > 0, name


def write_stl(path, tris):
    tris = np.array(tris, dtype=np.float32)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    rec = np.zeros(len(tris), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tris
    with open(path, "wb") as f:
        f.write(b"cable clip omega D7".ljust(80, b" "))
        f.write(np.uint32(len(tris)).tobytes())
        f.write(rec.tobytes())


if __name__ == "__main__":
    parts = {"chân trái": foot(-1), "chân phải": foot(1), "vòm": arch()}
    allt = []
    for k, t in parts.items():
        check(t, k)
        allt += t
    write_stl("cable_clip_D7.stl", allt)
    print(f"Chân đế A {A:.1f} mm. Lỗ vít tâm cách giữa {hx} mm, vách tới mút {end - hx - HOLE/2:.1f} mm, cao tổng {zc + ro:.1f} mm")
