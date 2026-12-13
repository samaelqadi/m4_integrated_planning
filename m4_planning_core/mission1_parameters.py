"""Initial flight-density and connection estimates, independent of a sampler."""

import math


def flight_sample_target(valid_volume_m3: float, spacing_m: float) -> int:
    """Estimate distinct regular aerial samples, excluding staging nodes."""
    if (not math.isfinite(valid_volume_m3) or valid_volume_m3 < 0
            or not math.isfinite(spacing_m) or spacing_m <= 0):
        raise ValueError("volume must be nonnegative and spacing must be positive")
    return math.ceil(valid_volume_m3 / spacing_m ** 3)


def flight_radius(valid_volume_m3: float, accepted: int, target_degree: float, *,
                  max_radius_m: float = math.inf) -> float | None:
    """Spherical-neighborhood approximation, with no fallback above the cap."""
    if (not math.isfinite(valid_volume_m3) or valid_volume_m3 < 0 or type(accepted) is not int
            or accepted < 0 or not math.isfinite(target_degree) or target_degree < 0
            or math.isnan(max_radius_m) or max_radius_m <= 0):
        raise ValueError("invalid flight radius parameters")
    if target_degree == 0:
        return 0.0
    if valid_volume_m3 == 0 or accepted <= 1 or target_degree > accepted - 1:
        return None
    radius = math.cbrt(3 * target_degree * valid_volume_m3 / (4 * math.pi * (accepted - 1)))
    return radius if radius <= max_radius_m else None
