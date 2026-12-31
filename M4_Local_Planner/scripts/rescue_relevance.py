"""Conservative rescue-target relevance for simulated mapping providers.

Only explicitly certified, completely solid cells can rule out the simulated
minimum target volume. Unknown and uncertified cells remain potentially open.
The output is a search-relevance mask, never an occupancy or motion mask.
"""
from dataclasses import dataclass
import math

import numpy as np
from scipy.ndimage import distance_transform_edt


@dataclass(frozen=True)
class RescueTargetModel:
    # A deliberately small synthetic target proxy; deployment requires a
    # validated human-target specification and certified solid evidence.
    minimum_diameter_m: float = .20
    geometry_uncertainty_m: float = .02
    subdivisions: int = 4

    def __post_init__(self):
        if not math.isfinite(self.minimum_diameter_m) or self.minimum_diameter_m <= 0:
            raise ValueError("minimum target diameter must be positive")
        if not math.isfinite(self.geometry_uncertainty_m) or self.geometry_uncertainty_m < 0:
            raise ValueError("geometry uncertainty must be nonnegative")
        if type(self.subdivisions) is not int or self.subdivisions < 1:
            raise ValueError("cell subdivisions must be positive")


def certified_non_target_cells(certified_solid, pitch, model=RescueTargetModel()):
    """Return cells that cannot intersect the minimum disk/sphere proxy.

    Work on an optimistic volume: all missing/uncertified data and the outside
    of the known map are potentially open. At every fine subcell, distance to
    a certified solid centre is an upper bound on clearance. Add the subcell
    half-diagonal and geometric uncertainty before rejecting any possible
    centre. Then over-approximate the union of occupied proxy volumes from all
    remaining centre cells. Only space outside that union is excluded.
    """
    solid=np.asarray(certified_solid)
    if solid.dtype!=np.bool_ or solid.ndim not in (2,3) or any(d<=0 for d in solid.shape):
        raise ValueError("certified solid evidence must be a nonempty boolean ground or air grid")
    if not math.isfinite(pitch) or pitch<=0:
        raise ValueError("pitch must be positive")
    radius=model.minimum_diameter_m/2
    if not solid.any() or radius<=model.geometry_uncertainty_m:
        return np.zeros(solid.shape,dtype=bool)
    steps=model.subdivisions
    fine_pitch=pitch/steps
    half_diagonal=math.sqrt(solid.ndim)*fine_pitch/2
    padding=math.ceil(radius/pitch)+1
    fine=np.pad(solid,padding,constant_values=False)
    for axis in range(solid.ndim):
        fine=np.repeat(fine,steps,axis=axis)
    rounding_allowance=8*math.ulp(max(radius,math.hypot(*(n*fine_pitch for n in fine.shape))))
    upper_clearance=distance_transform_edt(~fine,sampling=fine_pitch)+half_diagonal+model.geometry_uncertainty_m+rounding_allowance
    centres=upper_clearance>=radius
    # Certified solids can themselves be ruled out as a centre, except the
    # uncertainty boundary which is deliberately retained by the above bound.
    if not centres.any():
        return np.zeros(solid.shape,dtype=bool)
    possible_overlap=distance_transform_edt(~centres,sampling=fine_pitch)<=radius+2*half_diagonal+rounding_allowance
    block_shape=tuple(v for n in (d+2*padding for d in solid.shape) for v in (n,steps))
    possible=possible_overlap.reshape(block_shape).any(axis=tuple(range(1,2*solid.ndim,2)))
    interior=tuple(slice(padding,padding+d) for d in solid.shape)
    # Leave occupied classification to Mapping; only non-solid cells are
    # candidates for this separate exclusion certificate.
    return ~possible[interior] & ~solid


def relevant_unknown(grid, excluded=None):
    """Filter observation targets without modifying geometry or visibility."""
    unknown=np.asarray(grid)<0
    if excluded is None:
        return unknown
    mask=np.asarray(excluded)
    if mask.shape!=unknown.shape or mask.dtype!=np.bool_:
        raise ValueError("rescue exclusion mask must match the observation grid")
    return unknown & ~mask
