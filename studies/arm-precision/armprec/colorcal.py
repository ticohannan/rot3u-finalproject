"""Block color from the gripper camera itself: point the camera at the block from several directions and the
color range is worked out from what the middle of the picture shows (DD-PREC, FOL-9).

The arm is limp and held by hand while this runs, so nothing has to be typed: a countdown is drawn on the
live picture, and a sample is taken when it reaches zero if the box in the middle is filled by one color.
Light and shadow change a block's saturation and brightness much more than its hue, so samples from several
directions (toward the window, away from it, block in its own shadow, close, far) are pooled:

    per sample   pixels in the box, in HSV; those near the commonest hue are kept (the block), the rest
                 (background showing through, glare) dropped; mean and standard deviation of H, S, V
    pooled       weighted mean; variance = mean of (std^2 + (sample mean - pooled mean)^2), so the spread
                 BETWEEN the directions widens the range, which is the point. Hue is an angle: its mean is the
                 circular mean, class Atan2(x = sum w cos a, y = sum w sin a), Python math.atan2(y, x), a = 2 h deg
    range        mean +/- k * std per channel (vision.ColorModel), k = (2.5, 2.5, 3.0) by default

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
import math
import time

import cv2
import numpy as np

from rot3u_demo4 import profiles, vision


def box(shape, frac=0.14):
    """The sampling box: a square in the middle, side = frac of the picture's height. (x0, y0, x1, y1)."""
    H, W = shape[:2]
    h = max(6, int(frac * H / 2))
    return W // 2 - h, H // 2 - h, W // 2 + h, H // 2 + h


def sample(frame, frac=0.14, hue_tol=20.0, min_sat=35, min_keep=0.7, like=None, like_tol=30.0, mask=None):
    """Color statistics of the box. Returns a dict: ok, why (when not ok), n, kept (fraction of the box that is
    the main color), mean and std (H, S, V). like: an earlier sample's hue; one that differs by more than
    like_tol is refused (the box is on something else). mask (picture-sized, nonzero = take): these pixels are
    sampled in place of the box, for an object whose place in the picture is known."""
    if mask is not None:
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)[np.asarray(mask) > 0].astype(float)
        if len(hsv) < 50:
            return {"ok": False, "why": "the object's place is hardly in the picture", "kept": 0.0}
    else:
        x0, y0, x1, y1 = box(frame.shape, frac)
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame[y0:y1, x0:x1], (5, 5), 0), cv2.COLOR_BGR2HSV).reshape(-1, 3).astype(float)
    col = hsv[hsv[:, 1] >= min_sat]
    if len(col) < 0.3 * len(hsv):
        return {"ok": False, "why": "the box is mostly gray or white: fill it with the block", "kept": len(col) / len(hsv)}
    hist = np.bincount(col[:, 0].astype(int) % 180, minlength=180).astype(float)
    sm = sum(np.roll(hist, k) for k in range(-4, 5))
    mode = float(np.argmax(sm))
    near = np.abs(vision._hue_diff(col[:, 0], mode)) <= hue_tol
    px = col[near]
    kept = len(px) / len(hsv)
    a = np.radians(2.0 * px[:, 0])
    hm = (math.degrees(math.atan2(float(np.sin(a).mean()), float(np.cos(a).mean()))) / 2.0) % 180.0
    sh = float(np.sqrt(np.mean(vision._hue_diff(px[:, 0], hm) ** 2)))
    out = {"ok": True, "n": int(len(px)), "kept": kept, "mean": (hm, float(px[:, 1].mean()), float(px[:, 2].mean())),
           "std": (sh, float(px[:, 1].std()), float(px[:, 2].std()))}
    if kept < min_keep:
        out.update(ok=False, why=f"only {100 * kept:.0f} % of the box is one color: move closer so the block fills it")
    elif like is not None and abs(float(vision._hue_diff(hm, like))) > like_tol:
        out.update(ok=False, why="the box shows a different color from the first sample")
    return out


def pool(samples, name, k=(2.5, 2.5, 3.0)):
    """One vision.ColorModel from several samples (see the module text)."""
    s = [x for x in samples if x.get("ok")]
    if not s:
        raise ValueError("no samples")
    w = np.array([x["n"] for x in s], float); w /= w.sum()
    a = np.radians([2.0 * x["mean"][0] for x in s])
    hm = (math.degrees(math.atan2(float(w @ np.sin(a)), float(w @ np.cos(a)))) / 2.0) % 180.0
    dh = np.array([vision._hue_diff(x["mean"][0], hm) for x in s])
    mean = [hm]; std = [math.sqrt(float(w @ (np.array([x["std"][0] for x in s]) ** 2 + dh ** 2)))]
    for c in (1, 2):
        m = np.array([x["mean"][c] for x in s]); sd = np.array([x["std"][c] for x in s])
        mc = float(w @ m)
        mean.append(mc); std.append(math.sqrt(float(w @ (sd ** 2 + (m - mc) ** 2))))
    floor = (2.0, 8.0, 8.0)                        # one very even sample must not give a hair-thin range
    return vision.ColorModel(name, tuple(round(v, 2) for v in mean),
                             tuple(round(max(v, f), 2) for v, f in zip(std, floor)), tuple(k), int(sum(x["n"] for x in s)),
                             [f"gripper camera, {len(s)} directions, {time.strftime('%Y-%m-%d %H:%M')}"])


def draw(frame, frac, lines=(), model=None, good=None):
    """The picture with the box (white; green or red right after a sample), text, and, once there is a model,
    the mask it gives beside it."""
    img = frame.copy()
    x0, y0, x1, y1 = box(frame.shape, frac)
    col = (255, 255, 255) if good is None else ((0, 200, 0) if good else (0, 0, 255))
    cv2.rectangle(img, (x0, y0), (x1, y1), (0, 0, 0), 3); cv2.rectangle(img, (x0, y0), (x1, y1), col, 1 if good is None else 3)
    if model is not None:
        mask = vision.make_mask(frame, model.range())
        img = np.hstack([img, cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)])
    for i, s in enumerate(lines):
        cv2.putText(img, s, (8, 22 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, s, (8, 22 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    return img


HINTS = ("straight on, block filling the box", "from the left", "from the right", "from above",
         "with the block in shadow (your hand or the arm between it and the light)", "toward the brightest light or window",
         "closer", "farther (the box still filled)", "any other way it may be seen", "any other way it may be seen")


def collect(camera, name, n=8, every_s=4.0, first_s=7.0, frac=0.14, k=(2.5, 2.5, 3.0), show=True, say=print, width=900):
    """Hands-free sampling. A countdown runs on the live picture; at zero the box is sampled. A refused sample
    (box not filled by one color) is simply tried again after the next countdown. Ends after n samples or when
    the cell is interrupted (what was taken so far is kept). Returns (ColorModel or None, samples, pictures)."""
    widget = None
    if show:
        try:
            import ipywidgets
            from IPython.display import display
            widget = ipywidgets.Image(format="jpeg", width=width)
            display(widget)
        except Exception:                          # noqa: BLE001
            widget = None
    samples, shots = [], []
    model, flash, flash_until, msg = None, None, -1.0, ""
    frame, t, _ = camera.read()
    due = t + first_s
    i = 0
    try:
        while len(samples) < n:
            frame, t, _ = camera.read()
            i += 1
            if t >= due:
                s = sample(frame, frac, like=samples[0]["mean"][0] if samples else None)
                if s["ok"]:
                    samples.append(s); shots.append(frame.copy())
                    model = pool(samples, name, k)
                    msg = f"sample {len(samples)} taken"
                    say(f"sample {len(samples)}: H {s['mean'][0]:.0f} S {s['mean'][1]:.0f} V {s['mean'][2]:.0f} "
                        f"({100 * s['kept']:.0f} % of the box)")
                else:
                    msg = "not taken: " + s["why"]
                flash, flash_until = s["ok"], t + 1.0
                due = t + every_s
            if widget is not None and i % 2 == 0:
                nxt = len(samples)
                lines = [f"{len(samples)} of {n}. Next in {max(0.0, due - t):.0f} s: {HINTS[min(nxt, len(HINTS) - 1)]}", msg]
                widget.value = vision.to_jpeg(draw(frame, frac, lines, model, flash if t < flash_until else None), 70)
    except KeyboardInterrupt:
        say(f"stopped with {len(samples)} samples")
    return model, samples, shots


def coverage(model, shots, width=220):
    """The sampled pictures side by side with the final range's mask under each: every block should be white."""
    if not shots:
        return None
    r = model.range()
    cols = []
    for f in shots:
        s = width / f.shape[1]
        a = cv2.resize(f, None, fx=s, fy=s)
        m = cv2.resize(cv2.cvtColor(vision.make_mask(f, r), cv2.COLOR_GRAY2BGR), None, fx=s, fy=s)
        cols.append(np.vstack([a, m]))
    return np.hstack(cols)


def save_profile(model, obj, room, camera_cfg, size_mm, folder="profiles", notes=""):
    """Write profiles/<object>__<room>.json (rot3u_demo4.profiles.ObjectProfile), as the color picker route does."""
    cam = {"index": camera_cfg.get("index", 0), "name": camera_cfg.get("name", ""), "vid": camera_cfg.get("vid"),
           "pid": camera_cfg.get("pid"), "width": camera_cfg["width"], "height": camera_cfg["height"],
           "fps": float(camera_cfg.get("fps", 30)), "fmt": camera_cfg.get("fmt"),
           "orientation": list(camera_cfg.get("orientation", (0, False, False))), "properties": {}, "measured_fps": None}
    p = profiles.ObjectProfile(obj, room, cam, model.to_dict(), [], time.strftime("%Y-%m-%d %H:%M"),
                               notes or "color sampled with the gripper camera (armprec.colorcal)", float(size_mm))
    return p, p.save(folder)
