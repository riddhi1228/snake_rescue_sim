import math
import numpy as np
from snake_rescue_sim.gaits import SnakeGaits, proximity_reflex, free_space_heading
from snake_rescue_sim import thermal as th


def test_undulation_within_limits_and_travelling():
    g = SnakeGaits()
    qs = [g.step(0.02, 0.2, 0.0) for _ in range(500)]
    assert all(abs(a) <= g.joint_limit + 1e-9 for q in qs for a in q)
    # neighbouring joints are phase-shifted (travelling wave), not in sync
    q = np.array(qs)
    c = np.corrcoef(q[:, 4], q[:, 5])[0, 1]
    assert c < 0.95
    assert len(qs[0]) == 12


def test_turn_adds_offset_and_stop_holds_shape():
    g = SnakeGaits()
    base = np.mean([g.step(0.02, 0.2, 0.0) for _ in range(200)], axis=0)
    g2 = SnakeGaits()
    turned = np.mean([g2.step(0.02, 0.2, 0.5) for _ in range(200)], axis=0)
    assert np.mean(turned - base) < -0.1          # turn_sign = -1
    g3 = SnakeGaits()
    g3.step(0.02, 0.2, 0)
    a = g3.step(0.02, 0.0, 0)
    b = g3.step(0.02, 0.0, 0)
    assert a == b                                   # zero speed freezes the wave


def test_scan_moves_only_front_joints():
    g = SnakeGaits()
    g.set_mode("scan")
    qs = np.array([g.step(0.05, 0.0, 0.0) for _ in range(200)])
    assert np.ptp(qs[:, 0]) > 0.5 and np.allclose(qs[:, 3:], 0)


def test_reflex():
    v, w, blocked = proximity_reflex(0.2, 0.0, front=0.05, left=1.0, right=0.2)
    assert v == 0 and blocked and w > 0               # steer to the open left side
    v, w, blocked = proximity_reflex(0.2, 0.0, front=math.inf, left=1.0, right=0.2)
    assert v == 0.2 and not blocked and w == 0


def test_free_space():
    n = 361
    ranges = [3.0] * n
    inc = 2 * math.pi / (n - 1)
    amin = -math.pi
    for k in range(n):                     # wall straight ahead and to the right
        a = amin + k * inc
        if -0.6 < a < 0.25:
            ranges[k] = 0.15
    a, c = free_space_heading(ranges, amin, inc)
    assert a > 0.25 and c >= 0.25


def test_thermal_blob_and_bearing():
    w, h = 160, 120
    k = np.full((h, w), 295.0, dtype=np.float32)
    k[50:60, 20:30] = 309.0          # person on the left
    k[80:84, 120:124] = 338.0        # hot pipe
    raw = (k / 0.01).astype("<u2").tobytes()
    kk = th.l16_to_kelvin(raw, w, h)
    blobs = th.find_blobs(kk, 305.5, 315.0)
    assert len(blobs) == 1 and blobs[0]["area"] == 100
    az, el = th.pixel_to_angles(blobs[0]["u"], blobs[0]["v"], w, h, 0.995)
    assert az > 0 and el > 0         # left of centre, above centre
    u, v = th.angles_to_pixel(az, el, w, h, 0.995)
    assert abs(u - blobs[0]["u"]) < 1e-6 and abs(v - blobs[0]["v"]) < 1e-6
    hot = th.find_blobs(kk, 320, 2000, 4)
    assert len(hot) == 1
    assert th.false_color(kk).shape == (h, w, 3)
