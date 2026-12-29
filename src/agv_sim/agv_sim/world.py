"""world.py — xưởng 48 x 30 m có 4 băng tải: dùng chung cho xe giả, map AMCL và thế giới Gazebo (một nguồn, không lệch nhau).

Trạm: xe dừng ở điểm chờ, LÙI 1 m song song băng tải (băng tải bên PHẢI xe, mặt băng tải cách tâm xe 0,80 m).
"""
import math
import numpy as np

W = (-4.0, -7.0, 44.0, 23.0)


# điểm trên làn (vòng một chiều) + điểm vào / chờ / ra của trạm
NODES = {**{f"R{i:02d}": (4.0 * i, 0.0) for i in range(11)}, **{f"R{10+i}": (40.0, 4.0 * i) for i in range(1, 5)},
         **{f"R{14+i}": (40.0 - 4.0 * i, 16.0) for i in range(1, 11)}, **{f"R{24+i}": (0.0, 16.0 - 4.0 * i) for i in range(1, 4)},
         "SAi": (0.0, -3.0), "SA": (4.0, -3.0), "SAo": (6.0, -3.0), "SBi": (8.0, -3.0), "SB": (12.0, -3.0), "SBo": (14.0, -3.0),
         "SCi": (40.0, 19.0), "SC": (36.0, 19.0), "SCo": (34.0, 19.0), "SDi": (32.0, 19.0), "SD": (28.0, 19.0), "SDo": (26.0, 19.0)}


def box(x0, y0, x1, y1):
    p = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return [(p[i], p[(i + 1) % 4]) for i in range(4)]


# băng tải: (tên, x tâm khi xe đã vào vị trí, y mặt, hướng +1: mặt nhìn lên / -1: nhìn xuống)
CONV = {"SA": (3.0, -3.8, 1), "SB": (11.0, -3.8, 1), "SC": (37.0, 19.8, -1), "SD": (29.0, 19.8, -1)}


# 5.5: gương phản quang dán trên mặt băng tải (lệch so với tâm băng tải, m), mỗi đầu 2 gương, khoảng cách không đều
GUONG = (-1.2, -1.0, 0.75, 1.05)
GUONG_RONG = 0.08


def guong():
    """[(x0, y0, x1, y1)] nằm trước mặt băng tải 5 mm"""
    return [(cx + g - GUONG_RONG / 2, fy + .005 * d, cx + g + GUONG_RONG / 2, fy + .005 * d) for cx, fy, d in CONV.values() for g in GUONG]


def solids():
    """[(x0, y0, x1, y1, cao, loại)] — mọi vật trừ tường bao"""
    o = [(3, 3, 9, 6), (3, 9.5, 9, 13), (12, 3, 17, 6), (12.5, 9.5, 17, 13), (23, 3, 29, 6), (23, 10, 29, 13), (32, 3, 37, 7), (33, 10, 37, 13)]
    out = [(*r, 2.0, "ke") for r in o]
    for x in (0.0, 8.5, 16.0, 24.0, 32.5, 41.5):
        out += [(x - .2, -6.2, x + .2, -5.8, 2.5, "cot"), (x - .2, 21.3, x + .2, 21.7, 2.5, "cot")]
    for cx, fy, d in CONV.values():
        out.append((cx - 1.0, min(fy, fy - .7 * d), cx + 1.0, max(fy, fy - .7 * d), 0.8, "bang_tai"))
    return out


def segments():
    s = box(*W)
    for x0, y0, x1, y1, *_ in solids():
        s += box(x0, y0, x1, y1)
    return np.array([[a[0], a[1], b[0], b[1]] for a, b in s])


def raycast(S, x, y, ang, rmax, idx=False):
    """khoảng cách từ (x, y) theo các góc ang tới đoạn gần nhất"""
    dx, dy = np.cos(ang)[:, None], np.sin(ang)[:, None]
    ex, ey = S[:, 2] - S[:, 0], S[:, 3] - S[:, 1]
    ax, ay = S[:, 0] - x, S[:, 1] - y
    den = dx * ey - dy * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (ax * ey - ay * ex) / den
        u = (ax * dy - ay * dx) / den
    t = np.where((np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1), t, np.inf)
    r = t.min(axis=1)
    r = np.where(r <= rmax, r, np.inf)
    return (r, t.argmin(axis=1)) if idx else r


def write_map(path, res=0.05):
    x0, y0, x1, y1 = W[0] - 1, W[1] - 1, W[2] + 1, W[3] + 1
    w, h = int((x1 - x0) / res), int((y1 - y0) / res)
    m = np.full((h, w), 205, np.uint8)
    i0, j0, i1, j1 = int(1 / res), int(1 / res), w - int(1 / res), h - int(1 / res)
    m[j0:j1, i0:i1] = 254
    for ax, ay, bx, by in segments():
        n = int(math.hypot(bx - ax, by - ay) / res * 2) + 1
        for k in range(n + 1):
            px, py = ax + (bx - ax) * k / n, ay + (by - ay) * k / n
            m[min(h - 1, int((py - y0) / res)), min(w - 1, int((px - x0) / res))] = 0
    with open(path + ".pgm", "wb") as f:
        f.write(b"P5\n%d %d\n255\n" % (w, h) + m[::-1].tobytes())
    import os
    open(path + ".yaml", "w").write(f"image: {os.path.basename(path)}.pgm\nmode: trinary\nresolution: {res}\norigin: [{x0}, {y0}, 0.0]\n"
                                    "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")


def write_sdf(path):
    """Cùng xưởng đó cho Gazebo Harmonic."""
    C = {"ke": "0.45 0.5 0.58", "cot": "0.6 0.6 0.6", "bang_tai": "0.95 0.6 0.15", "tuong": "0.75 0.75 0.72"}
    x0, y0, x1, y1 = W
    t = 0.2
    ret = "".join(f'  <model name="guong_{k}"><static>true</static><pose>{(a + c) / 2:.3f} {(b + d) / 2:.3f} 0.3 0 0 0</pose><link name="l"><visual name="v">'
                  f'<geometry><box><size>{GUONG_RONG} 0.004 0.4</size></box></geometry><laser_retro>2000</laser_retro><material><ambient>1 1 1 1</ambient>'
                  '<diffuse>1 1 1 1</diffuse></material></visual></link></model>\n' for k, (a, b, c, d) in enumerate(guong()))
    all_ = [(x0 - t, y0 - t, x1 + t, y0, 1.5, "tuong"), (x0 - t, y1, x1 + t, y1 + t, 1.5, "tuong"),
            (x0 - t, y0, x0, y1, 1.5, "tuong"), (x1, y0, x1 + t, y1, 1.5, "tuong")] + solids()
    m = ""
    for k, (a, b, c, d, h, kind) in enumerate(all_):
        g = f"<geometry><box><size>{c - a:.3f} {d - b:.3f} {h}</size></box></geometry>"
        m += (f'  <model name="{kind}_{k}"><static>true</static><pose>{(a + c) / 2:.3f} {(b + d) / 2:.3f} {h / 2} 0 0 0</pose><link name="l">'
              f'<collision name="c">{g}</collision><visual name="v">{g}<material><ambient>{C[kind]} 1</ambient><diffuse>{C[kind]} 1</diffuse>'
              "</material></visual></link></model>\n")
    P = "".join(f'  <plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}"{b}\n' for f, n, b in (
        ("physics", "Physics", "/>"), ("user-commands", "UserCommands", "/>"), ("scene-broadcaster", "SceneBroadcaster", "/>"),
        ("contact", "Contact", "/>"), ("imu", "Imu", "/>"), ("sensors", "Sensors", "><render_engine>ogre2</render_engine></plugin>")))
    open(path, "w", encoding="utf-8").write(f'''<?xml version="1.0"?>
<!-- Sinh bởi: ros2 run agv_sim make_world (agv_sim/world.py). Xưởng 48 x 30 m, 4 băng tải. -->
<sdf version="1.10"><world name="tram_bang_tai">
  <physics name="p" type="ignored"><max_step_size>0.002</max_step_size><real_time_factor>1</real_time_factor></physics>
{P}  <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose><diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.4 0.2 -0.9</direction></light>
  <model name="nen"><static>true</static><link name="l"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>80 60</size></plane></geometry></collision><visual name="v"><geometry><plane><normal>0 0 1</normal><size>80 60</size></plane></geometry><material><ambient>0.85 0.85 0.85 1</ambient><diffuse>0.85 0.85 0.85 1</diffuse></material></visual></link></model>
{m}{ret}</world></sdf>
''')


def main():
    import sys
    out = sys.argv[1] if len(sys.argv) > 1 else "."
    write_map(out + "/tram_bang_tai")
    write_sdf(out + "/tram_bang_tai.sdf")
    print(f"-> {out}/tram_bang_tai.(pgm|yaml|sdf)")


if __name__ == "__main__":
    main()
