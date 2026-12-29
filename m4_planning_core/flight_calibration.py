"""Observed-volume calibration for flight roadmaps."""

from dataclasses import dataclass
from itertools import product
import math

import numpy as np
from scipy.signal import fftconvolve
from scipy.stats import binom

from .fly_validation import check_fly_position
from .mission1_parameters import flight_radius, flight_sample_target
from .prm_calibration import estimated_acceptance_probability, estimated_sampling_attempts


@dataclass(frozen=True)
class FlightVolume:
    valid_xyz: np.ndarray
    pitch_xyz_m: tuple[float, float, float]
    sampled_m3: float
    valid_m3: float


def estimate_flight_volume(world, clearance_m, *, probe_spacing_m=None, max_probes=100_000, previous=None, dirty_voxels=None,
                           half_height_m=None):
    """Estimate the volume of valid flight centers using midpoint quadrature."""
    if type(max_probes) is not int or max_probes < 1:
        raise ValueError("max_probes must be a positive integer")
    if world.airspace is None:
        return FlightVolume(np.zeros((0, 0, 0), dtype=bool), (0., 0., 0.), 0., 0.)
    grid = world.airspace.geometry
    spacing = grid.resolution_m if probe_spacing_m is None else probe_spacing_m
    if not math.isfinite(spacing) or spacing <= 0:
        raise ValueError("probe spacing must be positive and finite")
    widths = tuple(hi-lo for lo,hi in zip(grid.origin_xyz_m, grid.upper_xyz_m))
    counts = tuple(math.ceil(width/spacing) for width in widths)
    if math.prod(counts) > max_probes:
        # Coarsen quadrature only. Collision checks still use the native voxels.
        lower, upper = spacing, max(widths)
        for _ in range(48):
            trial = (lower + upper) / 2
            if math.prod(math.ceil(width / trial) for width in widths) <= max_probes:
                upper = trial
            else:
                lower = trial
        counts = tuple(math.ceil(width / upper) for width in widths)
    pitch = tuple(width/n for width,n in zip(widths, counts))
    axes = [lo+(np.arange(n)+.5)*dx for lo,n,dx in zip(grid.origin_xyz_m, counts, pitch)]
    if previous is None or dirty_voxels is None:
        valid = np.fromiter((check_fly_position(world, point, clearance_m, half_height_m=half_height_m).valid for point in product(*axes)),
                            dtype=bool, count=math.prod(counts)).reshape(counts)
    else:
        from scipy.ndimage import maximum_filter

        # Conservative cell dilation covers every stationary sphere dependency.
        # The extra cell absorbs closed faces and boundary roundoff.
        reach = math.ceil(max(clearance_m, half_height_m or 0.) / grid.resolution_m) + 2
        affected = maximum_filter(dirty_voxels, size=2*reach+1, mode="constant", cval=0)
        indexes = [np.minimum(count-1, np.floor((axis-lo)/grid.resolution_m).astype(int))
                   for axis,lo,count in zip(axes,grid.origin_xyz_m,reversed(grid.shape_zyx))]
        affected_xyz = affected.T[np.ix_(*indexes)]
        if previous.valid_xyz.shape != counts or previous.pitch_xyz_m != pitch:
            raise ValueError("previous calibration grid differs")
        valid = previous.valid_xyz.copy()
        for i,j,k in np.argwhere(affected_xyz):
            valid[i,j,k] = check_fly_position(world,(axes[0][i],axes[1][j],axes[2][k]),clearance_m,
                                              half_height_m=half_height_m).valid
    valid.setflags(write=False)
    sampled = math.prod(widths)
    return FlightVolume(valid, pitch, sampled, sampled * (int(valid.sum()) / valid.size))


@dataclass(frozen=True)
class FlightShape:
    radii_m: np.ndarray
    pair_probability: np.ndarray

    def degree(self, accepted, radius_m):
        return max(0, accepted - 1) * float(np.interp(radius_m, self.radii_m, self.pair_probability))

    def radius(self, accepted, degree, cap_m):
        if degree == 0:
            return 0.
        if accepted < 2 or degree > accepted - 1 or self.degree(accepted, cap_m) < degree:
            return None
        p = degree / (accepted - 1)
        i = int(np.searchsorted(self.pair_probability, p, side="left"))
        return min(cap_m, float(np.interp(p, self.pair_probability[i-1:i+1], self.radii_m[i-1:i+1])))


def fit_flight_shape(volume):
    """Estimate the boundary/obstacle-corrected valid-pair XYZ distance CDF."""
    if not volume.valid_m3:
        return FlightShape(np.array([0.]), np.array([0.]))
    mask = volume.valid_xyz.astype(float)
    counts = np.rint(fftconvolve(mask, mask[::-1, ::-1, ::-1], mode="full")).clip(min=0)
    offsets = np.ogrid[tuple(slice(1-n, n) for n in mask.shape)]
    squared = sum((offset*dx)**2 for offset,dx in zip(offsets, volume.pitch_xyz_m))
    distances = np.sqrt(squared)
    distances[tuple(n-1 for n in mask.shape)] = min(volume.pitch_xyz_m) / 2
    present = counts > 0
    support, bins = np.unique(distances[present], return_inverse=True)
    cumulative = np.cumsum(np.bincount(bins, weights=counts[present]))
    return FlightShape(np.r_[0., support], np.r_[0., cumulative/cumulative[-1]])


def adaptive_flight_parameters(volume, shape, *, spacing_m, target_degree, radius_cap_m, attempt_cap):
    """Report both radius estimates and the chance of a sampling shortfall."""
    if type(attempt_cap) is not int or attempt_cap < 0 or not math.isfinite(radius_cap_m) or radius_cap_m <= 0:
        raise ValueError("expected a nonnegative attempt cap and positive finite radius cap")
    accepted = flight_sample_target(volume.valid_m3, spacing_m)
    p = estimated_acceptance_probability(volume.valid_m3, volume.sampled_m3)
    expected = estimated_sampling_attempts(accepted, p)
    sphere = flight_radius(volume.valid_m3, accepted, target_degree, max_radius_m=radius_cap_m)
    corrected = shape.radius(accepted, target_degree, radius_cap_m)
    # The planning heuristic is for independent samples, not a guarantee for Halton.
    stressed = .8*p
    lo, hi = min(accepted, attempt_cap), attempt_cap if accepted else 0
    while lo < hi:
        mid = (lo+hi)//2
        if binom.cdf(accepted-1, mid, stressed) <= .05:
            hi = mid
        else:
            lo = mid+1
    return {"valid_volume_m3": volume.valid_m3, "sampling_volume_m3": volume.sampled_m3,
            "accepted_target": accepted, "spacing_m": spacing_m, "target_candidate_degree": target_degree,
            "sphere_radius_m": sphere, "shape_radius_m": corrected, "radius_cap_m": radius_cap_m,
            "degree_at_cap": shape.degree(accepted, radius_cap_m), "acceptance_estimate": p,
            "expected_attempts": expected, "attempt_budget": hi,
            "modeled_shortfall_at_budget": float(binom.cdf(accepted-1, hi, stressed)) if accepted else 0.}
