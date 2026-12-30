"""Extra landing spots for floor patches that the roadmap leaves without a usable one.

The roadmap tries one ground point per transition tile. A narrow landing area, a second floor patch in the
same tile (for example the far side of a gap) or a robot that cannot turn can then leave no usable landing.
This search looks only there. It is off unless the settings file turns it on.
"""

from dataclasses import dataclass
import math

import numpy as np
from scipy import ndimage

from .graph import NodeMode
from .heading_lattice import HeadingMotion
from .world import Occupancy


@dataclass(frozen=True)
class LandingSearchOptions:
    tries: int = 12               # most positions checked for one unserved patch
    spacing_m: float = .075       # least distance between two checked positions
    lower_height: bool = True     # also try the lowest legal takeoff height

    def __post_init__(self):
        if type(self.tries) is not int or self.tries < 1:
            raise ValueError("landing tries must be a positive integer")
        if not math.isfinite(self.spacing_m) or self.spacing_m <= 0:
            raise ValueError("landing spacing must be finite and positive")


def unserved_patches(world, pads, tile_m, support_radius_m, heading, drivable):
    """(tile centre, candidate positions) for each floor patch in a tile that has no usable landing."""
    g = world.geometry
    free = world.occupancy == Occupancy.FREE
    label, _ = ndimage.label(free, structure=np.ones((3, 3)))
    clear = ndimage.distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1] * g.resolution_m
    rows, cols = np.nonzero(clear >= support_radius_m)
    if not len(rows):
        return
    x = g.origin_x_m + (cols + .5) * g.resolution_m
    y = g.origin_y_m + (rows + .5) * g.resolution_m
    tx = np.floor((x - g.origin_x_m) / tile_m).astype(int)
    ty = np.floor((y - g.origin_y_m) / tile_m).astype(int)

    def key(px, py):
        col = min(g.cols - 1, max(0, int((px - g.origin_x_m) / g.resolution_m)))
        row = min(g.rows - 1, max(0, int((py - g.origin_y_m) / g.resolution_m)))
        return (math.floor((px - g.origin_x_m) / tile_m), math.floor((py - g.origin_y_m) / tile_m),
                int(label[row, col]))

    served = {key(p[0], p[1]) for pad in pads if pad.land.valid for p in pad.ground
              if p in drivable and (heading is None or abs(math.remainder(p[3] - heading, math.tau)) <= 1e-9)}
    keys = np.stack([tx, ty, label[rows, cols]], axis=1)
    patches, which = np.unique(keys, axis=0, return_inverse=True)
    for i, patch in enumerate(patches):
        if tuple(int(v) for v in patch) in served:
            continue
        members = np.nonzero(which.ravel() == i)[0]
        cx = g.origin_x_m + (patch[0] + .5) * tile_m
        cy = g.origin_y_m + (patch[1] + .5) * tile_m
        order = np.lexsort((y[members], x[members], np.hypot(x[members] - cx, y[members] - cy)))
        yield [(float(x[j]), float(y[j])) for j in members[order]]


def spread(points, spacing_m, limit):
    """The first `limit` points that are at least `spacing_m` apart."""
    kept = []
    for p in points:
        if all(math.dist(p, q) >= spacing_m for q in kept):
            kept.append(p)
            yield p
            if len(kept) == limit:
                return


@dataclass(frozen=True)
class LandingSearch:
    options: LandingSearchOptions
    heading: float | None         # fixed robot heading, or None if the robot can turn
    walk: object                  # ground position checker
    attach: object                # pose -> (poses, links): validated driving moves away from the spot
    min_height_m: float

    def spots(self, world, pads, tile_m, height_m, support_radius_m, usable, moves):
        """Yield (pose, height, poses, links). `usable(pose, height)` checks landing and flight access."""
        heights = [height_m]
        if self.options.lower_height and self.min_height_m < height_m:
            heights.append(self.min_height_m)
        yaw = 0. if self.heading is None else self.heading
        # a landing only counts if the robot can move on from it
        onward = {HeadingMotion.FORWARD}
        if self.heading is None:
            onward.add(HeadingMotion.ROTATE)
        drivable = {e.source for e in moves if e.movement in onward}
        for points in unserved_patches(world, pads, tile_m, support_radius_m, self.heading, drivable):
            found = None
            for x, y in spread(points, self.options.spacing_m, self.options.tries):
                state = self.walk.check_state(world, x, y)
                if not state.valid:
                    continue
                pose = (x, y, state.ground_z_m, yaw, NodeMode.WALK)
                height = next((h for h in heights if usable(pose, h)), None)
                if height is None:
                    continue
                poses, links = self.attach(pose)
                if links:
                    found = (pose, height, poses, links)
                    break
            if found:
                yield found
