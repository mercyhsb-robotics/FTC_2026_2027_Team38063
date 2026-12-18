"""BioBuzz 38063 rear Limelight 3A SnapScript (shop bench card FL-CP-2; not compiled into the app).

Paste it into a Python pipeline slot in the camera's web UI (docs/bench/LIMELIGHT_BENCH.md). It finds:
  - POLLEN balls (yellow, 71 mm) and NECTAR balls (red or blue, 91 mm): round blobs (circularity and size filters).
  - ROBOT SIGNs (red or blue rectangles): rectangle fill and aspect filters.
  - FLOWER box fill: ball-colored pixels and blobs inside a box the robot sends (llrobot inputs, deg).

llpython layout, version 1, always LENGTH = 98 doubles, zero-padded (must match LlPythonUnpacker.java):
  [0]      version (1)
  [1]      nBall (0-12)
  [2..73]  12 x (class, txDeg, tyDeg, wPx, hPx, countEst), biggest (nearest) first
  [74]     nSign (0-4)
  [75..94] 4 x (color, txDeg, tyDeg, wPx, hPx), biggest first
  [95]     flowerColoredPx, [96] flowerBlobs, [97] procMs (time spent in this script, ms)
Ball class: 1 POLLEN, 2 NECTAR_RED, 3 NECTAR_BLUE. Sign color: 1 RED, 2 BLUE.
countEst = how many balls one blob holds (touching balls merge into one blob): area / area of one ball of the blob's thickness.
tx/ty (deg) are in the SENSOR frame: tx + = right, ty + = up in the picture, as the camera is mounted on the bench (landscape).
The rear mount is planned PORTRAIT: then the robot code swaps the axes, this script does not.

llrobot inputs (Limelight3A.updatePythonInputs, 8 doubles):
  [0..3] tx0, ty0, tx1, ty1 = two corners of the FLOWER box (deg); all four 0 = the whole picture.
  [4]    > 0 = LENGTH-CAP TEST: llpython is exactly int(llrobot[4]) doubles 0, 1, 2, ... (the bench sweeps the length).

The boxes drawn on the returned picture show only in the camera's web UI; the robot code never streams video.
OpenCV and numpy only.
"""
import math
import time

import cv2
import numpy as np

# ---- Layout (FIXED: must match LlPythonUnpacker.java)
VERSION = 1
MAX_BALLS = 12
BALL_FIELDS = 6
MAX_SIGNS = 4
SIGN_FIELDS = 5
LENGTH = 1 + 1 + MAX_BALLS * BALL_FIELDS + 1 + MAX_SIGNS * SIGN_FIELDS + 3   # 98
POLLEN = 1
NECTAR_RED = 2
NECTAR_BLUE = 3
SIGN_RED = 1
SIGN_BLUE = 2
LENGTH_TEST_INPUT = 4    # llrobot index of the length-cap test

# ---- Camera (FIXED: Limelight 3A spec, 640 x 480, landscape)
HFOV_DEG = 54.5
VFOV_DEG = 42.0

# ---- Colors, OpenCV HSV (H 0-179, S and V 0-255). TUNE on camera under the shop lights.
YELLOW_LO = (18, 100, 90)      # TUNE: POLLEN
YELLOW_HI = (35, 255, 255)     # TUNE
RED_LO_1 = (0, 120, 70)        # TUNE: red wraps around H = 0, so two ranges
RED_HI_1 = (8, 255, 255)       # TUNE
RED_LO_2 = (170, 120, 70)      # TUNE
RED_HI_2 = (179, 255, 255)     # TUNE
BLUE_LO = (100, 120, 60)       # TUNE
BLUE_HI = (125, 255, 255)      # TUNE

# ---- Shape filters. TUNE on camera.
OPEN_KERNEL_PX = 3             # TUNE: noise removal (px; 1 = off)
MIN_BALL_AREA_PX = 40          # TUNE: about 7 px across, a POLLEN ball near 5 m
BALL_CIRCULARITY_MIN = 0.45    # TUNE: 4 pi area / perimeter^2; circle 1.0, square 0.785, two touching balls about 0.5
MIN_SIGN_AREA_PX = 150         # TUNE
SIGN_RECT_FILL_MIN = 0.85      # TUNE: area / its turned rectangle; rectangle 1.0, circle 0.785
SIGN_ASPECT_MIN = 1.2          # TUNE: long / short side of the turned rectangle
SIGN_ASPECT_MAX = 4.0          # TUNE
MIN_FLOWER_BLOB_PX = 30        # TUNE: smallest blob counted in the FLOWER box (px)

# ---- Drawing (BGR; web UI only)
DRAW_COLOR = {POLLEN: (0, 255, 255), NECTAR_RED: (0, 0, 255), NECTAR_BLUE: (255, 0, 0)}
SIGN_DRAW_COLOR = {SIGN_RED: (0, 0, 180), SIGN_BLUE: (180, 0, 0)}
FLOWER_DRAW_COLOR = (255, 255, 255)
TEXT_COLOR = (0, 255, 0)


def _contours(mask):
    """Outer contours; works with OpenCV 3 (3 return values) and 4 (2)."""
    return cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]


def _mask(hsv, ranges, kernel):
    m = None
    for lo, hi in ranges:
        part = cv2.inRange(hsv, np.array(lo, dtype=np.uint8), np.array(hi, dtype=np.uint8))
        m = part if m is None else cv2.bitwise_or(m, part)
    if kernel is not None:
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, kernel)
    return m


class _Lens:
    """Pixel <-> angle (deg) for this picture size, pinhole model from the FOV."""

    def __init__(self, width, height):
        self.w = width
        self.h = height
        self.fx = (width / 2.0) / math.tan(math.radians(HFOV_DEG / 2.0))
        self.fy = (height / 2.0) / math.tan(math.radians(VFOV_DEG / 2.0))

    def deg(self, x, y):
        return (math.degrees(math.atan((x - self.w / 2.0) / self.fx)),
                math.degrees(math.atan((self.h / 2.0 - y) / self.fy)))

    def px(self, tx, ty):
        return (self.w / 2.0 + self.fx * math.tan(math.radians(tx)),
                self.h / 2.0 - self.fy * math.tan(math.radians(ty)))


def _shapes(mask, lens, ball_class, sign_color, balls, signs):
    """Sorts the blobs of one color mask into balls and signs (appended as dicts)."""
    for c in _contours(mask):
        area = cv2.contourArea(c)
        if area < MIN_BALL_AREA_PX:
            continue
        x, y, w, h = cv2.boundingRect(c)
        (_, _), (rw, rh), _ = cv2.minAreaRect(c)
        long_side = max(rw, rh)
        short_side = max(1.0, min(rw, rh))
        tx, ty = lens.deg(x + w / 2.0, y + h / 2.0)
        if sign_color and area >= MIN_SIGN_AREA_PX:
            fill = area / max(1.0, rw * rh)
            aspect = long_side / short_side
            if fill >= SIGN_RECT_FILL_MIN and SIGN_ASPECT_MIN <= aspect <= SIGN_ASPECT_MAX:
                signs.append({"color": sign_color, "tx": tx, "ty": ty, "w": w, "h": h, "area": area, "c": c})
                continue
        perimeter = cv2.arcLength(c, True)
        circularity = 4.0 * math.pi * area / (perimeter * perimeter) if perimeter > 0 else 0.0
        if circularity < BALL_CIRCULARITY_MIN:
            continue
        one_ball = math.pi * (short_side / 2.0) ** 2
        count = max(1, int(round(area / one_ball)))
        balls.append({"cls": ball_class, "tx": tx, "ty": ty, "w": w, "h": h, "count": count, "area": area, "c": c})


def _flower_box(llrobot, lens):
    """FLOWER box in px (x0, y0, x1, y1) from llrobot[0..3] (deg); the whole picture when all are 0."""
    v = [float(llrobot[i]) if i < len(llrobot) else 0.0 for i in range(4)]
    if v == [0.0, 0.0, 0.0, 0.0]:
        return 0, 0, lens.w, lens.h
    xa, ya = lens.px(v[0], v[1])
    xb, yb = lens.px(v[2], v[3])
    x0 = int(max(0, min(lens.w, min(xa, xb))))
    x1 = int(max(0, min(lens.w, max(xa, xb))))
    y0 = int(max(0, min(lens.h, min(ya, yb))))
    y1 = int(max(0, min(lens.h, max(ya, yb))))
    return x0, y0, x1, y1


def pack(balls, signs, flower_px, flower_blobs, proc_ms):
    """The llpython list (LENGTH doubles, zero-padded). balls and signs are already sorted, biggest first."""
    out = [0.0] * LENGTH
    out[0] = float(VERSION)
    nb = min(len(balls), MAX_BALLS)
    out[1] = float(nb)
    for i in range(nb):
        b = balls[i]
        k = 2 + i * BALL_FIELDS
        out[k:k + BALL_FIELDS] = [float(b["cls"]), float(b["tx"]), float(b["ty"]), float(b["w"]), float(b["h"]), float(b["count"])]
    base = 2 + MAX_BALLS * BALL_FIELDS
    ns = min(len(signs), MAX_SIGNS)
    out[base] = float(ns)
    for i in range(ns):
        s = signs[i]
        k = base + 1 + i * SIGN_FIELDS
        out[k:k + SIGN_FIELDS] = [float(s["color"]), float(s["tx"]), float(s["ty"]), float(s["w"]), float(s["h"])]
    out[LENGTH - 3] = float(flower_px)
    out[LENGTH - 2] = float(flower_blobs)
    out[LENGTH - 1] = float(proc_ms)
    return out


def runPipeline(image, llrobot):
    t0 = time.perf_counter()
    if llrobot is None:
        llrobot = []
    n_test = int(llrobot[LENGTH_TEST_INPUT]) if len(llrobot) > LENGTH_TEST_INPUT and llrobot[LENGTH_TEST_INPUT] > 0 else 0
    if n_test > 0:
        cv2.putText(image, "LENGTH TEST %d" % n_test, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, TEXT_COLOR, 2)
        return np.array([[]]), image, [float(i) for i in range(n_test)]

    lens = _Lens(image.shape[1], image.shape[0])
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    kernel = np.ones((OPEN_KERNEL_PX, OPEN_KERNEL_PX), np.uint8) if OPEN_KERNEL_PX > 1 else None
    yellow = _mask(hsv, [(YELLOW_LO, YELLOW_HI)], kernel)
    red = _mask(hsv, [(RED_LO_1, RED_HI_1), (RED_LO_2, RED_HI_2)], kernel)
    blue = _mask(hsv, [(BLUE_LO, BLUE_HI)], kernel)

    balls = []
    signs = []
    _shapes(yellow, lens, POLLEN, 0, balls, signs)
    _shapes(red, lens, NECTAR_RED, SIGN_RED, balls, signs)
    _shapes(blue, lens, NECTAR_BLUE, SIGN_BLUE, balls, signs)
    balls.sort(key=lambda b: b["h"], reverse=True)       # taller = nearer
    signs.sort(key=lambda s: s["area"], reverse=True)

    x0, y0, x1, y1 = _flower_box(llrobot, lens)
    flower_px = 0
    flower_blobs = 0
    if x1 > x0 and y1 > y0:
        colored = cv2.bitwise_or(cv2.bitwise_or(yellow, red), blue)[y0:y1, x0:x1]
        flower_px = cv2.countNonZero(colored)
        flower_blobs = sum(1 for c in _contours(colored) if cv2.contourArea(c) >= MIN_FLOWER_BLOB_PX)

    for b in balls[:MAX_BALLS]:
        x, y, w, h = cv2.boundingRect(b["c"])
        cv2.rectangle(image, (x, y), (x + w, y + h), DRAW_COLOR[b["cls"]], 2)
    for s in signs[:MAX_SIGNS]:
        x, y, w, h = cv2.boundingRect(s["c"])
        cv2.rectangle(image, (x, y), (x + w, y + h), SIGN_DRAW_COLOR[s["color"]], 3)
    cv2.rectangle(image, (x0, y0), (max(x0, x1 - 1), max(y0, y1 - 1)), FLOWER_DRAW_COLOR, 1)

    everything = [b["c"] for b in balls] + [s["c"] for s in signs]
    largest = max(everything, key=cv2.contourArea) if everything else np.array([[]])
    proc_ms = (time.perf_counter() - t0) * 1000.0
    cv2.putText(image, "b%d s%d f%d %.1fms" % (len(balls), len(signs), flower_blobs, proc_ms), (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, TEXT_COLOR, 2)
    return largest, image, pack(balls[:MAX_BALLS], signs[:MAX_SIGNS], flower_px, flower_blobs, proc_ms)
