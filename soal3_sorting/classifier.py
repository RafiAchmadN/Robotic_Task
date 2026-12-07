"""Klasifikasi warna balok (merah/hijau/biru) dari sensor warna. Murni numpy -> bisa diuji offline.

Dua metode, dibandingkan lewat confusion matrix:
  - HSVWindow      : ambang hue (jendela sudut) + syarat saturasi/value
  - NearestCentroid: centroid per kelas pada fitur (cos h, sin h, s, v), jarak ternormalisasi simpangan baku kelas
"""
from __future__ import annotations

import colorsys
import json

import numpy as np

CLASSES = ["red", "green", "blue"]


def rgb_to_hsv(rgb):
    r, g, b = [float(x) for x in rgb]
    return colorsys.rgb_to_hsv(r, g, b)  # h,s,v dalam [0,1]


def block_rgb(img: np.ndarray, s_min: float = 0.35, v_min: float = 0.15, min_pixels: int = 20):
    """Rata-rata RGB piksel 'berwarna' (jenuh) pada citra sensor (H x W x 3, 0..1). None bila tidak ada balok.
    Latar (sabuk abu-abu) bersaturasi rendah sehingga terbuang oleh mask."""
    x = np.asarray(img, float).reshape(-1, 3)
    mx, mn = x.max(1), x.min(1)
    sat = (mx - mn) / np.maximum(mx, 1e-9)
    m = (sat > s_min) & (mx > v_min)
    if m.sum() < min_pixels:
        return None
    return x[m].mean(axis=0)


def _feat(rgb):
    h, s, v = rgb_to_hsv(rgb)
    a = 2 * np.pi * h
    return np.array([np.cos(a), np.sin(a), s, v])


class HSVWindow:
    """Jendela hue: merah di sekitar 0, hijau 1/3, biru 2/3. Lebar jendela dicari dari sampel (margin dari sudut terjauh)."""

    CENTERS = {"red": 0.0, "green": 1 / 3, "blue": 2 / 3}

    def __init__(self, half_width=0.08, s_min=0.4):
        self.half_width, self.s_min = half_width, s_min

    def fit(self, X, y):
        dev = {c: [] for c in CLASSES}
        for x, c in zip(X, y):
            h, s, v = rgb_to_hsv(x)
            d = abs((h - self.CENTERS[c] + 0.5) % 1.0 - 0.5)
            dev[c].append(d)
        self.half_width = max(max(v) for v in dev.values()) * 1.5 + 0.02
        return self

    def predict(self, rgb):
        h, s, v = rgb_to_hsv(rgb)
        if s < self.s_min:
            return None
        d = {c: abs((h - ctr + 0.5) % 1.0 - 0.5) for c, ctr in self.CENTERS.items()}
        c = min(d, key=d.get)
        return c if d[c] <= self.half_width else None


class NearestCentroid:
    def fit(self, X, y):
        F = np.array([_feat(x) for x in X])
        y = np.array(y)
        self.mu = {c: F[y == c].mean(0) for c in CLASSES}
        self.sd = {c: np.maximum(F[y == c].std(0), 0.03) for c in CLASSES}   # lantai simpangan baku agar stabil
        return self

    def predict(self, rgb):
        f = _feat(rgb)
        d = {c: float(np.sqrt((((f - self.mu[c]) / self.sd[c]) ** 2).sum())) for c in CLASSES}
        return min(d, key=d.get)

    def to_json(self, path):
        json.dump({"mu": {c: v.tolist() for c, v in self.mu.items()}, "sd": {c: v.tolist() for c, v in self.sd.items()}},
                  open(path, "w"), indent=2)

    @staticmethod
    def from_json(path):
        d, m = json.load(open(path)), NearestCentroid()
        m.mu = {c: np.array(v) for c, v in d["mu"].items()}
        m.sd = {c: np.array(v) for c, v in d["sd"].items()}
        return m


def confusion_matrix(y_true, y_pred):
    """Baris = kelas sebenarnya, kolom = prediksi (+ kolom 'none' bila classifier menolak)."""
    cols = CLASSES + ["none"]
    M = np.zeros((len(CLASSES), len(cols)), int)
    for t, p in zip(y_true, y_pred):
        M[CLASSES.index(t), cols.index(p if p in CLASSES else "none")] += 1
    return M


def accuracy(M):
    return float(np.trace(M[:, : len(CLASSES)]) / max(M.sum(), 1))


def format_confusion(M):
    cols = CLASSES + ["none"]
    lines = ["true\\pred " + " ".join(f"{c:>6s}" for c in cols)]
    for i, c in enumerate(CLASSES):
        lines.append(f"{c:9s} " + " ".join(f"{v:6d}" for v in M[i]))
    return "\n".join(lines)
