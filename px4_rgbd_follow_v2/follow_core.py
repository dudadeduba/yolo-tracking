"""A minimal, testable body-frame follower controller.

No PX4, camera, or ML dependencies. For educational SITL-first use only.
"""
from dataclasses import dataclass
import math
from typing import Optional


@dataclass(frozen=True)
class Observation:
    # The time the camera image was acquired, measured by time.monotonic().
    timestamp: float
    bearing_rad: float          # right positive in camera/image view
    forward_m: float            # approximate horizontal forward clearance
    confidence: float


@dataclass(frozen=True)
class Command:
    forward_m_s: float = 0.0
    right_m_s: float = 0.0
    down_m_s: float = 0.0
    yaw_rate_deg_s: float = 0.0
    status: str = "STOP"


@dataclass
class Settings:
    target_m: float = 2.2
    min_distance_m: float = 1.5
    distance_deadband_m: float = 0.20
    bearing_deadband_deg: float = 3.0
    yaw_first_deg: float = 13.0
    max_forward_m_s: float = 0.20
    max_yaw_deg_s: float = 12.0
    kp_forward: float = 0.35  # 1/s
    kp_yaw: float = 1.1        # yaw rate [rad/s] per rad bearing
    max_advance_age_s: float = 0.30
    min_conf: float = 0.30
    # Fail-closed: no automatic backward motion, no lateral motion.


def clamp(value, lower, upper):
    return min(upper, max(lower, value))


class Follower:
    def __init__(self, settings: Settings):
        if not math.isfinite(settings.target_m) or settings.target_m <= settings.min_distance_m:
            raise ValueError("Target distance must exceed minimum distance")
        self.cfg = settings

    def command(self, observation: Optional[Observation], now: float) -> Command:
        p = self.cfg
        if observation is None:
            return Command(status="NO_TARGET")
        if not (math.isfinite(now) and math.isfinite(observation.timestamp)
                and math.isfinite(observation.bearing_rad)
                and math.isfinite(observation.forward_m)
                and math.isfinite(observation.confidence)):
            return Command(status="INVALID")
        age = now - observation.timestamp
        if age < -0.05 or age > p.max_advance_age_s:
            return Command(status="STALE")
        if observation.confidence < p.min_conf:
            return Command(status="LOW_CONFIDENCE")
        d = observation.forward_m
        if d <= p.min_distance_m:
            # Stop translational follow; do not blindly reverse.
            return Command(status="TOO_CLOSE")
        bearing_deg = math.degrees(observation.bearing_rad)
        if abs(bearing_deg) <= p.bearing_deadband_deg:
            yaw_deg_s = 0.0
        else:
            yaw_deg_s = clamp(math.degrees(p.kp_yaw * observation.bearing_rad),
                              -p.max_yaw_deg_s, p.max_yaw_deg_s)

        distance_error = d - p.target_m
        forward = 0.0
        if distance_error > p.distance_deadband_m:
            forward = clamp(p.kp_forward * distance_error, 0.0, p.max_forward_m_s)

        if abs(bearing_deg) >= p.yaw_first_deg:
            forward = 0.0
        elif abs(bearing_deg) > p.bearing_deadband_deg:
            forward *= clamp((p.yaw_first_deg - abs(bearing_deg)) /
                             (p.yaw_first_deg - p.bearing_deadband_deg), 0.0, 1.0)

        return Command(forward, 0.0, 0.0, yaw_deg_s, status="TRACKING")
