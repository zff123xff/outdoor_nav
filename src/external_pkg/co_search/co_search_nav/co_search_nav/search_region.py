"""Search-area boundary interface, independent of task parsing and co-search policy.

Regions expose a local planning frame, finite storage bounds, a world/local
transform, and a membership mask. The current implementation is a rotated
rectangle; future region providers can supply rolling or growing bounds without
changing task validation or the exploration algorithm.
"""
from abc import ABC, abstractmethod
from dataclasses import dataclass
import math


class SearchRegion(ABC):
    """Geometric contract consumed by the task adapter and map publisher."""

    @property
    @abstractmethod
    def center_x(self):
        """Region origin in the world map frame."""

    @property
    @abstractmethod
    def center_y(self):
        """Region origin in the world map frame."""

    @property
    @abstractmethod
    def yaw(self):
        """Yaw of the region-local planning frame in the world frame."""

    @property
    @abstractmethod
    def local_bounds(self):
        """Finite map-storage bounds as (min_x, max_x, min_y, max_y)."""

    @property
    @abstractmethod
    def area_m2(self):
        """Searchable area used by bounded-task metrics, or None if unbounded."""

    @abstractmethod
    def to_world(self, x, y):
        """Transform a point from region-local to world coordinates."""

    @abstractmethod
    def to_local(self, x, y):
        """Transform a point from world to region-local coordinates."""

    @abstractmethod
    def contains_local(self, x, y, margin=0.0):
        """Return whether a local-frame point lies inside the searchable area."""

    @abstractmethod
    def boundary_points(self):
        """Ordered world-frame points describing the searchable boundary."""

    def mask_local_grid(self, xs, ys):
        """Return a boolean grid mask in the region-local frame."""
        import numpy as np
        x_grid, y_grid = np.meshgrid(xs, ys)
        contains = np.frompyfunc(self.contains_local, 2, 1)
        return contains(x_grid, y_grid).astype(bool)


@dataclass(frozen=True)
class RectangleRegion(SearchRegion):
    """Finite search region centered at ENU (east, north), with yaw in radians."""

    east: float
    north: float
    length: float
    width: float
    yaw: float = 0.0

    def __post_init__(self):
        values = (self.east, self.north, self.length, self.width, self.yaw)
        if not all(math.isfinite(float(v)) for v in values):
            raise ValueError('rectangle region values must be finite')
        if self.length <= 0 or self.width <= 0:
            raise ValueError('rectangle region dimensions must be positive')

    @property
    def center_x(self):
        return self.east

    @property
    def center_y(self):
        return self.north

    @property
    def local_bounds(self):
        return (-self.length / 2, self.length / 2,
                -self.width / 2, self.width / 2)

    @property
    def area_m2(self):
        return self.length * self.width

    def to_world(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.east + c*x - s*y, self.north + s*x + c*y

    def to_local(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = x-self.east, y-self.north
        return c*dx+s*dy, -s*dx+c*dy

    def contains_local(self, x, y, margin=0.0):
        return (abs(x) <= self.length/2-margin and
                abs(y) <= self.width/2-margin)

    def mask_local_grid(self, xs, ys):
        import numpy as np
        return ((np.abs(np.asarray(ys)[:, None]) <= self.width/2) &
                (np.abs(np.asarray(xs)[None, :]) <= self.length/2))

    def contains(self, x, y, margin=0.0):
        return self.contains_local(*self.to_local(x, y), margin=margin)

    def closest_point(self, x, y, margin=0.0):
        u, v = self.to_local(x, y)
        half_x = max(0.0, self.length/2-margin)
        half_y = max(0.0, self.width/2-margin)
        return self.to_world(max(-half_x, min(half_x, u)),
                             max(-half_y, min(half_y, v)))

    def boundary_points(self):
        return self.corners()

    def corners(self):
        return [self.to_world(x, y) for x, y in [
            (-self.length/2, -self.width/2),
            (self.length/2, -self.width/2),
            (self.length/2, self.width/2),
            (-self.length/2, self.width/2),
        ]]

    # Compatibility methods for existing area-search callers.
    world = to_world
    local = to_local
