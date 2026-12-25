"""Fast, conservative RGB-aligned Z16 depth estimation for thin-legged objects.

Expects a 2-D NumPy Z16 array aligned to the colour image and a scale in m/unit.
Invalid data returns None; callers must not command forward motion on None.
"""
from dataclasses import dataclass
import math
from typing import Optional, Sequence

import numpy as np


@dataclass(frozen=True)
class DepthResult:
    raw_m: float
    filtered_m: float
    support: int
    valid_samples: int
    consecutive: int
    points_m: tuple


@dataclass
class DepthConfig:
    min_m: float = 0.35
    max_m: float = 5.0
    patch_radius: int = 1                 # radius 1 => a 3x3 neighbourhood
    min_patch_pixels: int = 3
    min_support: int = 3                  # at least 3 of 9 patch medians agree
    abs_cluster_m: float = 0.16
    rel_cluster: float = 0.08
    max_jump_m: float = 0.35
    reset_gap_s: float = 0.65
    alpha: float = 0.30
    warmup_frames: int = 3


class DepthEstimator:
    """Keeps depth-specific state separate from the camera and PX4 threads."""

    def __init__(self, config: Optional[DepthConfig] = None):
        self.cfg = config or DepthConfig()
        self.reset()

    def reset(self):
        self.last_depth: Optional[float] = None
        self.filtered: Optional[float] = None
        self.last_valid_t: Optional[float] = None
        self.last_input_t: Optional[float] = None
        self.consecutive = 0
        self.last_reason = "RESET"
        self.last_samples = ()

    def mark_missing(self, now: float):
        # Any invalid frame makes the current observation unusable. Do NOT
        # advance the last_valid timestamp and do NOT reuse old values.
        self.consecutive = 0
        if self.last_input_t is not None and now - self.last_input_t > self.cfg.reset_gap_s:
            self.reset()
        self.last_reason = "MISSING"

    def update(self, z16: np.ndarray, box: Sequence[float],
               scale_m: float, now: float) -> Optional[DepthResult]:
        c = self.cfg
        if (not isinstance(z16, np.ndarray) or z16.ndim != 2 or z16.dtype != np.uint16 or
                not math.isfinite(scale_m) or scale_m <= 0 or
                not math.isfinite(now)):
            self.mark_missing(now)
            self.last_reason = "BAD_INPUT"
            return None

        if self.last_input_t is not None and now <= self.last_input_t:
            self.mark_missing(now)
            self.last_reason = "OLD_FRAME"
            return None
        if self.last_input_t is not None and now - self.last_input_t > c.reset_gap_s:
            self.reset()  # enables reacquisition at a different depth

        try:
            x1, y1, x2, y2 = (float(v) for v in box)
        except (ValueError, TypeError):
            self.mark_missing(now)
            return None
        if not all(map(math.isfinite, (x1, y1, x2, y2))):
            self.mark_missing(now)
            return None

        height, width = z16.shape
        bw, bh = x2 - x1, y2 - y1
        if bw < 15 or bh < 15:
            self.mark_missing(now)
            self.last_reason = "SMALL_BOX"
            return None

        # Deliberately bias toward the upper torso/body: robot dog legs have gaps.
        samples = []
        near_patches = 0
        r = c.patch_radius
        for ry in (0.25, 0.40, 0.55):
            for rx in (0.25, 0.50, 0.75):
                px = int(round(x1 + bw * rx))
                py = int(round(y1 + bh * ry))
                xa, xb = max(0, px-r), min(width, px+r+1)
                ya, yb = max(0, py-r), min(height, py+r+1)
                if xa >= xb or ya >= yb:
                    continue
                patch = z16[ya:yb, xa:xb]
                # Filter raw integers first; convert only a handful of pixels.
                good = patch[patch > 0].astype(np.float32) * scale_m
                if np.count_nonzero(good < c.min_m) >= c.min_patch_pixels:
                    near_patches += 1
                good = good[np.isfinite(good) & (good >= c.min_m) & (good <= c.max_m)]
                if good.size >= c.min_patch_pixels:
                    samples.append(float(np.median(good)))

        self.last_samples = tuple(samples)
        if near_patches >= c.min_support:
            self.mark_missing(now)
            self.last_reason = "BELOW_MIN_DEPTH"
            return None
        if len(samples) < c.min_support:
            self.mark_missing(now)
            self.last_reason = "TOO_FEW_SAMPLES"
            return None

        # A background peak and a target peak can both appear inside a bbox.
        # Find all reasonably supported, narrow depth clusters.
        candidates = []
        for seed in samples:
            tol = max(c.abs_cluster_m, c.rel_cluster * seed)
            group = [x for x in samples if abs(x-seed) <= tol]
            if len(group) >= c.min_support:
                candidates.append((float(np.median(group)), len(group)))
        if not candidates:
            self.mark_missing(now)
            self.last_reason = "NO_CONSISTENT_CLUSTER"
            return None

        # A continuous stream of rejected background depths is not a gap.
        self.last_input_t = now
        if self.last_depth is not None:
            # Prefer a consistent surface near the previously seen target.
            reachable = [(d, n) for d, n in candidates
                         if abs(d - self.last_depth) <= c.max_jump_m]
            if not reachable:
                self.mark_missing(now)
                self.last_reason = "JUMP_REJECTED"
                return None
            depth, support = min(reachable,
                                 key=lambda item: (abs(item[0]-self.last_depth), -item[1]))
        else:
            # Initially prefer a near supported surface, NOT a single nearest pixel.
            # Foreground occluders remain a possible source of ambiguity.
            depth, support = min(candidates, key=lambda item: (item[0], -item[1]))

        if self.filtered is None:
            self.filtered = depth
        else:
            self.filtered = c.alpha * depth + (1.0-c.alpha) * self.filtered
        self.last_depth = depth
        self.last_valid_t = now
        self.consecutive += 1
        self.last_reason = "OK"
        return DepthResult(depth, self.filtered, support,
                           len(samples), self.consecutive, tuple(samples))
