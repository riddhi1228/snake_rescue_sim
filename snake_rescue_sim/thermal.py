"""Thermal (LWIR) victim detection helpers - numpy only, no OpenCV."""
import math
import numpy as np


def l16_to_kelvin(data, width, height, resolution=0.01, big_endian=False):
    """Gazebo thermal camera with L16 format: pixel = temperature[K] / resolution."""
    dt = np.dtype(">u2") if big_endian else np.dtype("<u2")
    arr = np.frombuffer(bytes(data), dtype=dt, count=width * height).reshape(height, width)
    return arr.astype(np.float32) * resolution


def label_blobs(mask):
    """4-connected component labelling (iterative flood fill). Returns (labels, count)."""
    h, w = mask.shape
    labels = np.zeros((h, w), dtype=np.int32)
    count = 0
    ys, xs = np.nonzero(mask)
    for y0, x0 in zip(ys, xs):
        if labels[y0, x0]:
            continue
        count += 1
        stack = [(y0, x0)]
        labels[y0, x0] = count
        while stack:
            y, x = stack.pop()
            for ny, nx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not labels[ny, nx]:
                    labels[ny, nx] = count
                    stack.append((ny, nx))
    return labels, count


def find_blobs(kelvin, t_min, t_max, min_area=6):
    """Blobs whose temperature lies in [t_min, t_max]. Returns list of dicts sorted by area."""
    mask = (kelvin >= t_min) & (kelvin <= t_max)
    labels, n = label_blobs(mask)
    blobs = []
    for k in range(1, n + 1):
        ys, xs = np.nonzero(labels == k)
        if len(xs) < min_area:
            continue
        t = kelvin[ys, xs]
        blobs.append({"u": float(xs.mean()), "v": float(ys.mean()), "area": int(len(xs)),
                      "t_mean": float(t.mean()), "t_max": float(t.max()),
                      "bbox": (int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max()))})
    blobs.sort(key=lambda b: -b["area"])
    return blobs


def pixel_to_angles(u, v, width, height, hfov):
    """Pinhole model. Returns (azimuth, elevation) in rad, azimuth positive to the left."""
    f = (width / 2.0) / math.tan(hfov / 2.0)
    az = math.atan2((width / 2.0) - u, f)
    el = math.atan2((height / 2.0) - v, f)
    return az, el


def angles_to_pixel(az, el, width, height, hfov):
    f = (width / 2.0) / math.tan(hfov / 2.0)
    return (width / 2.0) - f * math.tan(az), (height / 2.0) - f * math.tan(el)


def false_color(kelvin, t_lo=290.0, t_hi=320.0):
    """Iron-bow-like palette, returns HxWx3 uint8."""
    x = np.clip((kelvin - t_lo) / (t_hi - t_lo), 0.0, 1.0)
    r = np.clip(3.0 * x, 0, 1)
    g = np.clip(3.0 * x - 1.0, 0, 1)
    b = np.clip(np.where(x < 0.33, 0.5 + 1.5 * x, 3.0 - 3.0 * x), 0, 1) * (x < 0.9) + (x >= 0.9) * (x - 0.9) * 10
    return (np.stack([r, g, np.clip(b, 0, 1)], axis=-1) * 255).astype(np.uint8)


def draw_box(img, bbox, color=(0, 255, 0)):
    x0, y0, x1, y1 = bbox
    img[y0, x0:x1 + 1] = color
    img[y1, x0:x1 + 1] = color
    img[y0:y1 + 1, x0] = color
    img[y0:y1 + 1, x1] = color
    return img
