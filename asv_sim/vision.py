"""Deteksi warna (HSV) dengan OpenCV. Frame input: array RGB (H, W, 3) uint8."""
import cv2
import numpy as np

# Rentang HSV OpenCV (H 0-180). Air di world sengaja abu-abu (saturasi rendah)
# supaya tidak ikut terdeteksi sebagai biru.
HSV = {
    'red': [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (180, 255, 255))],
    'green': [((40, 110, 50), (85, 255, 255))],
    'blue': [((100, 130, 50), (130, 255, 255))],
}
DRAW = {'red': (255, 40, 40), 'green': (40, 255, 60), 'blue': (60, 140, 255)}


def color_mask(frame_rgb, color):
    hsv = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2HSV)
    m = None
    for lo, hi in HSV[color]:
        part = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        m = part if m is None else cv2.bitwise_or(m, part)
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def find_blobs(frame_rgb, color, min_area=15):
    """Daftar blob warna `color`, terbesar dulu."""
    m = color_mask(frame_rgb, color)
    n, _, stats, cent = cv2.connectedComponentsWithStats(m, connectivity=8)
    out = []
    for i in range(1, n):
        x, y, w, h, area = (int(v) for v in stats[i])
        if area < min_area:
            continue
        out.append(dict(color=color, x=x, y=y, w=w, h=h, area=area,
                        cx=float(cent[i][0]), cy=float(cent[i][1]),
                        fill=area / float(w * h)))
    out.sort(key=lambda b: -b['area'])
    return out


def is_square(b, lo=0.75, hi=1.33, min_fill=0.80):
    """Kotak? rasio lebar:tinggi ~1 dan hampir penuh terisi warna."""
    return lo <= b['w'] / float(b['h']) <= hi and b['fill'] >= min_fill


def crop_square(frame_rgb, b, margin=1.6, out=256):
    half = int(max(b['w'], b['h']) * margin / 2)
    pad = half + 2
    padded = cv2.copyMakeBorder(frame_rgb, pad, pad, pad, pad,
                                cv2.BORDER_REPLICATE)
    cx, cy = int(b['cx']) + pad, int(b['cy']) + pad
    crop = padded[cy - half:cy + half, cx - half:cx + half]
    return cv2.resize(crop, (out, out), interpolation=cv2.INTER_AREA)


def annotate(frame_rgb, dets):
    img = frame_rgb.copy()
    for color, blobs in dets.items():
        for b in blobs:
            col = DRAW[color]
            cv2.rectangle(img, (b['x'], b['y']), (b['x'] + b['w'], b['y'] + b['h']), col, 2)
            cv2.putText(img, f"{color} {b['area']}", (b['x'], max(12, b['y'] - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1)
    return img
