"""Gait generators and reflexes for the 12-joint yaw-only flipper snake (pure Python, no ROS)."""
import math

TWO_PI = 2.0 * math.pi


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class SnakeGaits:
    """Joint-angle generator.

    Joint 1 sits right behind the head, joint N at the tail. All joints are yaw (vertical axis),
    so the available gaits are planar: lateral undulation (serpenoid), concertina, head scan.
    """

    MODES = ("undulation", "concertina", "scan", "straight", "hold")

    def __init__(self, n_joints=12, amplitude=0.55, waves=1.2, head_taper=(0.5, 0.75),
                 joint_limit=1.15, wave_length_m=0.85, slip_efficiency=0.4, max_freq=0.8,
                 max_offset=0.3, turn_sign=-1.0):
        self.n = n_joints
        self.amplitude = amplitude
        self.beta = TWO_PI * waves / n_joints          # phase lag between neighbouring joints
        self.taper = list(head_taper)                   # smaller swing near the head = steadier camera
        self.joint_limit = joint_limit
        # forward speed of a serpenoid ~ f * wavelength * slip_efficiency
        self.speed_per_hz = wave_length_m * slip_efficiency
        self.max_freq = max_freq
        self.max_offset = max_offset
        self.turn_sign = turn_sign
        self.scan_freq = 0.12
        self.phase = 0.0
        self.mode = "undulation"
        self.last = [0.0] * n_joints

    def set_mode(self, mode):
        if mode not in self.MODES:
            raise ValueError(f"unknown gait '{mode}', choose from {self.MODES}")
        self.mode = mode

    def amp(self, i):
        return self.amplitude * (self.taper[i] if i < len(self.taper) else 1.0)

    def freq_for_speed(self, v):
        return clamp(v / self.speed_per_hz, -self.max_freq, self.max_freq)

    def step(self, dt, speed, turn):
        """speed: desired forward speed (m/s, negative = reverse); turn: desired yaw rate (rad/s).
        Returns list of joint position targets (rad)."""
        f = self.freq_for_speed(speed)
        if self.mode == "scan":
            f = self.scan_freq          # sweep runs on its own clock, body stays put
        gamma = clamp(self.turn_sign * 0.6 * turn, -self.max_offset, self.max_offset)
        self.phase = (self.phase + TWO_PI * f * dt) % TWO_PI
        m = self.mode
        if m == "hold":
            q = list(self.last)
        elif m == "straight":
            q = [0.0] * self.n
        elif m == "undulation":
            # wave travels head -> tail (phase - i*beta) => body moves head-first
            q = [self.amp(i) * math.sin(self.phase - i * self.beta) + gamma for i in range(self.n)]
        elif m == "concertina":
            # a localised S-bend (raised-cosine pulse) travels backward; the rest stays straight and
            # anchors. With rolling wheels this is weak - included because the real robot has it.
            q = []
            width = 4.0
            for i in range(self.n):
                x = ((self.phase / TWO_PI) * (self.n + width) - i) % (self.n + width)
                bump = 0.5 * (1 - math.cos(TWO_PI * x / width)) if x < width else 0.0
                sgn = 1.0 if (i % 2 == 0) else -1.0
                q.append(1.0 * sgn * bump + gamma)
        elif m == "scan":
            # body still, head sweeps +/- ~60 deg using the first three joints (camera/thermal survey)
            s = math.sin(self.phase)
            q = [0.0] * self.n
            q[0], q[1], q[2] = -0.5 * s, -0.35 * s, -0.2 * s
        else:
            q = [0.0] * self.n
        q = [clamp(a, -self.joint_limit, self.joint_limit) for a in q]
        self.last = q
        return q


def proximity_reflex(speed, turn, front, left, right, stop=0.10, slow=0.35, max_bias=0.6):
    """Slow down near frontal obstacles and steer toward the more open side.
    Ranges in metres (use float('inf') when nothing is seen). Returns (speed, turn, blocked)."""
    if speed <= 0.0:
        return speed, turn, False
    scale = clamp((front - stop) / (slow - stop), 0.0, 1.0)
    bias = 0.0
    if scale < 1.0:
        l = min(left, 4.0)
        r = min(right, 4.0)
        bias = (1.0 if l >= r else -1.0) * (1.0 - scale) * max_bias
    return speed * scale, turn + bias, front <= stop


def free_space_heading(ranges, angle_min, angle_inc, fov=1.05, min_clear=0.25):
    """Pick a steering direction from a 2D scan: centre of the widest gap within +/- fov.
    Returns (heading_rad, clearance_m)."""
    best_score, best_ang, best_clear = -1.0, 0.0, 0.0
    n = len(ranges)
    step = max(1, int(0.05 / max(angle_inc, 1e-6)))
    for k in range(0, n, step):
        a = angle_min + k * angle_inc
        if abs(a) > fov:
            continue
        # clearance = min range in a +/- 8 deg window around a (snake body needs some width)
        w = max(1, int(0.14 / max(angle_inc, 1e-6)))
        window = [ranges[j] for j in range(max(0, k - w), min(n, k + w + 1))]
        window = [r if math.isfinite(r) else 12.0 for r in window]
        c = min(window) if window else 0.0
        score = c - 0.4 * abs(a)          # prefer straight ahead when equally clear
        if c >= min_clear and score > best_score:
            best_score, best_ang, best_clear = score, a, c
    return best_ang, best_clear
