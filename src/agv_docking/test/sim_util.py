"""Mô phỏng động học xe vi sai + laser giả nhìn mặt bên băng tải (dùng cho test lõi docking)."""
import math, random
from agv_docking.detect import scan_to_points


class World:
    def __init__(self, face_y=0.80, refl_x=None, gap_x=None, noise=0.004, seed=1, side=1):
        self.face_y, self.refl_x, self.gap_x, self.noise, self.side = face_y, refl_x, gap_x, noise, side
        self.rng = random.Random(seed)

    def scan(self, pose):
        """Laser 360° tại tâm robot, 0.25°/tia; mặt băng tải là đoạn y = side*face_y, x ∈ [-4, 4]."""
        x, y, yaw = pose
        ranges, its = [], []
        n = 1440
        inc = 2 * math.pi / n
        for i in range(n):
            a = -math.pi + i * inc + yaw
            dy = math.sin(a)
            r = float("inf")
            it = 10.0
            if abs(dy) > 1e-6:
                t = (self.side * self.face_y - y) / dy
                hx = x + t * math.cos(a)
                if t > 0 and -4.0 <= hx <= 4.0 and not (self.gap_x and self.gap_x[0] <= hx <= self.gap_x[1]):
                    r = t + self.rng.gauss(0, self.noise)
                    if self.refl_x is not None and abs(hx - self.refl_x) <= 0.04:
                        it = 200.0
            ranges.append(r)
            its.append(it)
        return scan_to_points(ranges, -math.pi, inc, its)


def drive(pose, v, w, dt):
    x, y, yaw = pose
    return (x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, yaw + w * dt)
