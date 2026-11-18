"""Mount calibration, body-frame conversion and two-anchor fusion.

Conventions follow the plan: body frame is +X forward, +Y left, +Z up.
Nothing here decides whether it is safe to move; that belongs to the
controller and, outdoors, to the not-yet-built execution layer.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from .config import AnchorConfig, CalibrationConfig, FusionConfig


class CalibrationError(RuntimeError):
    """Body coordinates were requested while calibration is not confirmed."""


@dataclass(frozen=True)
class Observation:
    anchor: str
    distance_m: float
    azimuth_deg: float
    elevation_deg: float
    received_at: float
    anchor_id: int
    tag_id: int


@dataclass(frozen=True)
class AnchorFix:
    anchor: str
    anchor_id: int
    received_at: float
    valid: bool
    reason: str | None
    x: float | None
    y: float | None
    quality: float
    raw_distance_m: float
    raw_azimuth_deg: float
    raw_elevation_deg: float
    used_azimuth_deg: float | None
    angle_tier: str | None


@dataclass(frozen=True)
class TargetEstimate:
    valid: bool
    x: float | None
    y: float | None
    distance_m: float | None
    bearing_rad: float | None
    quality: float
    sources: tuple[str, ...]
    reason: str | None
    fixes: tuple[AnchorFix, ...]
    smoothed: bool
    updated_at: float | None
    # Unsmoothed values.  Protection checks (proximity, behind, jumps) use
    # these so handover interpolation can never hide a close or discontinuous
    # measurement.
    raw_x: float | None = None
    raw_y: float | None = None
    raw_distance_m: float | None = None
    raw_bearing_rad: float | None = None


def invalid_target(reason: str, fixes: tuple[AnchorFix, ...] = ()) -> TargetEstimate:
    return TargetEstimate(
        valid=False,
        x=None,
        y=None,
        distance_m=None,
        bearing_rad=None,
        quality=0.0,
        sources=(),
        reason=reason,
        fixes=fixes,
        smoothed=False,
        updated_at=None,
        raw_x=None,
        raw_y=None,
        raw_distance_m=None,
        raw_bearing_rad=None,
    )


def wrap_deg(angle: float) -> float:
    return ((angle + 180.0) % 360.0) - 180.0


def _matmul(a: tuple[tuple[float, ...], ...], b: tuple[tuple[float, ...], ...]) -> tuple[tuple[float, ...], ...]:
    return tuple(
        tuple(sum(a[row][k] * b[k][col] for k in range(3)) for col in range(3))
        for row in range(3)
    )


def rotation_matrix(yaw_deg: float, pitch_deg: float, roll_deg: float) -> tuple[tuple[float, ...], ...]:
    cy, sy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    cp, sp = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    cr, sr = math.cos(math.radians(roll_deg)), math.sin(math.radians(roll_deg))
    rz = ((cy, -sy, 0.0), (sy, cy, 0.0), (0.0, 0.0, 1.0))
    ry = ((cp, 0.0, sp), (0.0, 1.0, 0.0), (-sp, 0.0, cp))
    rx = ((1.0, 0.0, 0.0), (0.0, cr, -sr), (0.0, sr, cr))
    return _matmul(rz, _matmul(ry, rx))


def _range_quality(distance_m: float, anchor: AnchorConfig) -> float:
    if anchor.max_range_m is None:
        return 1.0
    span = anchor.max_range_m - anchor.min_range_m
    if span <= 0.0:
        return 0.5
    near_edge = anchor.min_range_m + 0.75 * span
    if distance_m <= near_edge:
        return 1.0
    return max(0.4, 1.0 - 0.6 * (distance_m - near_edge) / (anchor.max_range_m - near_edge))


def _invalid_fix(observation: Observation, reason: str, azimuth: float | None = None) -> AnchorFix:
    return AnchorFix(
        anchor=observation.anchor,
        anchor_id=observation.anchor_id,
        received_at=observation.received_at,
        valid=False,
        reason=reason,
        x=None,
        y=None,
        quality=0.0,
        raw_distance_m=observation.distance_m,
        raw_azimuth_deg=observation.azimuth_deg,
        raw_elevation_deg=observation.elevation_deg,
        used_azimuth_deg=azimuth,
        angle_tier=None,
    )


def correct_measurement(distance_m: float, azimuth_deg: float, elevation_deg: float,
                        anchor: AnchorConfig) -> tuple[float, float, float]:
    """Apply reference offsets before angle lookup and mount transformation.

    This does not certify calibration or turn a measurement into a valid fix.
    Distance is never clamped: nonphysical corrected ranges must be rejected.
    """
    return (distance_m + anchor.distance_offset_m,
            wrap_deg(azimuth_deg * (-1.0 if anchor.azimuth_invert else 1.0)
                     + anchor.azimuth_offset_deg),
            elevation_deg + anchor.elevation_offset_deg)


def observation_to_body(
    observation: Observation,
    anchor: AnchorConfig,
    calibration: CalibrationConfig,
) -> AnchorFix:
    if not (
        calibration.calibrated
        and calibration.distance_is_slant is not None
        and anchor.calibrated
    ):
        raise CalibrationError(
            f"anchor {anchor.name}: mount calibration or distance model is not confirmed"
        )

    values = (observation.distance_m, observation.azimuth_deg, observation.elevation_deg)
    if not all(math.isfinite(value) for value in values):
        return _invalid_fix(observation, "non_finite")
    if observation.distance_m <= 0:
        return _invalid_fix(observation, "range_out_of_range")

    distance, azimuth, elevation_deg = correct_measurement(*values, anchor)
    if not all(math.isfinite(value) for value in (distance, azimuth, elevation_deg)):
        return _invalid_fix(observation, "non_finite")
    if abs(elevation_deg) > anchor.max_abs_elevation_deg:
        return _invalid_fix(observation, "elevation_out_of_range")
    if not anchor.accepts_range(distance):
        return _invalid_fix(observation, "range_out_of_range")

    if anchor.azimuth_calibration:
        table = anchor.azimuth_calibration
        if azimuth < table[0][0] or azimuth > table[-1][0]:
            return _invalid_fix(observation, "outside_calibrated_angles", azimuth=azimuth)
        for (x0, y0), (x1, y1) in zip(table, table[1:]):
            if x0 <= azimuth <= x1:
                azimuth = y0 + (azimuth - x0) * (y1 - y0) / (x1 - x0)
                break
    if abs(azimuth) > anchor.limit_azimuth_deg:
        return _invalid_fix(observation, "angle_out_of_range", azimuth=azimuth)

    tier = "reliable" if abs(azimuth) <= anchor.reliable_azimuth_deg else "degraded"
    elevation = math.radians(elevation_deg)
    azimuth_rad = math.radians(azimuth)

    if calibration.distance_is_slant:
        local = (
            distance * math.cos(elevation) * math.cos(azimuth_rad),
            distance * math.cos(elevation) * math.sin(azimuth_rad),
            distance * math.sin(elevation),
        )
    else:
        if abs(anchor.mount.pitch_deg) > 1e-9 or abs(anchor.mount.roll_deg) > 1e-9:
            # The vendor's "horizontal distance" definition has not been
            # confirmed for a tilted mount; do not guess a compensation.
            return _invalid_fix(observation, "horizontal_model_tilt_unsupported", azimuth=azimuth)
        local = (
            distance * math.cos(azimuth_rad),
            distance * math.sin(azimuth_rad),
            0.0,
        )

    rotation = rotation_matrix(anchor.mount.yaw_deg, anchor.mount.pitch_deg, anchor.mount.roll_deg)
    x = rotation[0][0] * local[0] + rotation[0][1] * local[1] + rotation[0][2] * local[2] + anchor.mount.x
    y = rotation[1][0] * local[0] + rotation[1][1] * local[1] + rotation[1][2] * local[2] + anchor.mount.y
    if not (math.isfinite(x) and math.isfinite(y)):
        return _invalid_fix(observation, "non_finite", azimuth=azimuth)

    angle_quality = 1.0 if tier == "reliable" else 0.35
    quality = angle_quality * _range_quality(distance, anchor)
    return AnchorFix(
        anchor=observation.anchor,
        anchor_id=observation.anchor_id,
        received_at=observation.received_at,
        valid=True,
        reason=None,
        x=x,
        y=y,
        quality=quality,
        raw_distance_m=observation.distance_m,
        raw_azimuth_deg=observation.azimuth_deg,
        raw_elevation_deg=observation.elevation_deg,
        used_azimuth_deg=azimuth,
        angle_tier=tier,
    )


class FusionTracker:
    def __init__(self, config: FusionConfig, freshness_s: float):
        self._config = config
        self._freshness_s = freshness_s
        self._last: TargetEstimate | None = None
        self._smooth_from: tuple[float, float] | None = None
        self._smooth_start = 0.0
        self._smooth_from_at: float | None = None

    def reset(self) -> None:
        self._last = None
        self._smooth_from = None
        self._smooth_start = 0.0
        self._smooth_from_at = None

    def update(self, fixes: tuple[AnchorFix, ...], now: float) -> TargetEstimate:
        fresh = tuple(
            fix
            for fix in fixes
            if fix.valid and math.isfinite(fix.received_at) and now - fix.received_at <= self._freshness_s
        )
        if not fresh:
            return self._finish(invalid_target("no_fresh_fix", fixes), now)
        if len(fresh) == 1:
            only = fresh[0]
            if only.angle_tier != "reliable":
                return self._finish(invalid_target("single_anchor_degraded", fixes), now)
            estimate = self._single(only)
        else:
            estimate = self._combine(fresh)
        return self._finish(estimate, now)

    def _single(self, fix: AnchorFix) -> TargetEstimate:
        assert fix.x is not None and fix.y is not None
        distance = math.hypot(fix.x, fix.y)
        bearing = math.atan2(fix.y, fix.x)
        return TargetEstimate(
            valid=True,
            x=fix.x,
            y=fix.y,
            distance_m=distance,
            bearing_rad=bearing,
            quality=fix.quality,
            sources=(fix.anchor,),
            reason=None,
            fixes=(fix,),
            smoothed=False,
            updated_at=fix.received_at,
            raw_x=fix.x,
            raw_y=fix.y,
            raw_distance_m=distance,
            raw_bearing_rad=bearing,
        )

    def _combine(self, fixes: tuple[AnchorFix, ...]) -> TargetEstimate:
        first, second = fixes[0], fixes[1]
        assert first.x is not None and first.y is not None
        assert second.x is not None and second.y is not None

        time_gap_ms = abs(first.received_at - second.received_at) * 1000.0
        if time_gap_ms > self._config.time_tolerance_ms:
            newer = first if first.received_at >= second.received_at else second
            if newer.angle_tier != "reliable":
                return invalid_target("peer_time_skew_degraded", fixes)
            estimate = self._single(newer)
            return replace(estimate, reason="peer_time_skew", fixes=fixes)

        separation = math.hypot(first.x - second.x, first.y - second.y)
        if separation > self._config.position_tolerance_m:
            reliable = [item for item in (first, second) if item.angle_tier == "reliable"]
            if len(reliable) == 1:
                chosen = reliable[0]
                return replace(
                    self._single(chosen),
                    reason=f"anchors_disagree_selected_{chosen.anchor}",
                    fixes=fixes,
                )
            if len(reliable) == 2:
                if first.quality >= second.quality * self._config.select_quality_ratio:
                    return replace(
                        self._single(first),
                        reason=f"anchors_disagree_selected_{first.anchor}",
                        fixes=fixes,
                    )
                if second.quality >= first.quality * self._config.select_quality_ratio:
                    return replace(
                        self._single(second),
                        reason=f"anchors_disagree_selected_{second.anchor}",
                        fixes=fixes,
                    )
            return invalid_target("anchors_disagree", fixes)

        weight_sum = first.quality + second.quality
        if weight_sum <= 0.0:
            return invalid_target("zero_weight", fixes)
        x = (first.x * first.quality + second.x * second.quality) / weight_sum
        y = (first.y * first.quality + second.y * second.quality) / weight_sum
        sources = tuple(sorted((first.anchor, second.anchor)))
        distance = math.hypot(x, y)
        bearing = math.atan2(y, x)
        return TargetEstimate(
            valid=True,
            x=x,
            y=y,
            distance_m=distance,
            bearing_rad=bearing,
            quality=weight_sum / 2.0,
            sources=sources,
            reason=None,
            fixes=fixes,
            smoothed=False,
            updated_at=max(first.received_at, second.received_at),
            raw_x=x,
            raw_y=y,
            raw_distance_m=distance,
            raw_bearing_rad=bearing,
        )

    def _finish(self, estimate: TargetEstimate, now: float) -> TargetEstimate:
        if not estimate.valid:
            self._smooth_from = None
            self._smooth_from_at = None
            self._last = estimate
            return estimate

        assert estimate.x is not None and estimate.y is not None
        previous = self._last
        if (
            previous is not None
            and previous.valid
            and previous.updated_at is not None
            and previous.raw_x is not None
            and previous.raw_y is not None
            and estimate.raw_x is not None
            and estimate.raw_y is not None
        ):
            gap = now - previous.updated_at
            jump = math.hypot(estimate.raw_x - previous.raw_x, estimate.raw_y - previous.raw_y)
            if gap <= self._freshness_s and jump > self._config.handover_jump_m:
                self._smooth_from = None
                self._smooth_from_at = None
                source_changed = set(previous.sources) != set(estimate.sources)
                result = invalid_target(
                    "handover_discontinuity" if source_changed else "target_jump",
                    estimate.fixes,
                )
                self._last = result
                return result
            if gap <= self._freshness_s and set(previous.sources) != set(estimate.sources):
                self._smooth_from = (previous.raw_x, previous.raw_y)
                self._smooth_start = now
                self._smooth_from_at = previous.updated_at

        if self._smooth_from is not None and self._smooth_from_at is not None:
            window = self._config.handover_smooth_ms / 1000.0
            elapsed = now - self._smooth_start
            history_age = now - self._smooth_from_at
            if window > 0.0 and 0.0 <= elapsed <= window and history_age <= self._freshness_s:
                alpha = 0.5 + 0.5 * (elapsed / window)
                x = alpha * estimate.raw_x + (1.0 - alpha) * self._smooth_from[0]
                y = alpha * estimate.raw_y + (1.0 - alpha) * self._smooth_from[1]
                estimate = replace(
                    estimate,
                    x=x,
                    y=y,
                    distance_m=math.hypot(x, y),
                    bearing_rad=math.atan2(y, x),
                    smoothed=True,
                    # The blend is only as fresh as its oldest contribution.
                    updated_at=min(
                        estimate.updated_at or now,
                        self._smooth_from_at + self._freshness_s,
                    ),
                )
            else:
                self._smooth_from = None
                self._smooth_from_at = None

        self._last = estimate
        return estimate
