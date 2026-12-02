"""Read PCT tomograms and plan over their traversable elevation layers."""

import heapq
import math
import pickle

import numpy as np


class TomogramMap:
    def __init__(self, path, cost_barrier=50.0, max_step_m=0.20, base_height_m=0.5):
        # Pickle is the reference project's on-disk format. Only load trusted maps.
        with open(path, 'rb') as stream:
            data = pickle.load(stream)
        if not isinstance(data, dict):
            raise ValueError('tomogram must contain a dictionary')
        for key in ('data', 'resolution', 'center', 'slice_h0', 'slice_dh'):
            if key not in data:
                raise ValueError(f'tomogram missing {key}')
        grid = np.asarray(data['data'], dtype=np.float32)
        if grid.ndim != 4 or grid.shape[0] != 5 or min(grid.shape[1:]) < 1:
            raise ValueError('tomogram data must have shape [5, layers, x, y]')
        self.resolution = float(data['resolution'])
        self.slice_h0 = float(data['slice_h0'])
        self.slice_dh = float(data['slice_dh'])
        self.center = np.asarray(data['center'], dtype=np.float64)
        if (not np.isfinite(self.resolution) or self.resolution <= 0 or
                not np.isfinite(self.slice_h0) or not np.isfinite(self.slice_dh) or
                self.slice_dh <= 0 or self.center.shape != (2,) or
                not np.isfinite(self.center).all()):
            raise ValueError('invalid tomogram geometry')
        self.max_step_m = float(max_step_m)
        self.base_height_m = float(base_height_m)
        if (not np.isfinite(self.max_step_m) or self.max_step_m <= 0 or
                not np.isfinite(self.base_height_m) or self.base_height_m <= 0):
            raise ValueError('invalid robot height or maximum step')
        self.cost = grid[0]
        self.elevation = grid[3]
        self.ceiling = grid[4]
        # PCT writes NaN ceiling where no overhead obstacle was observed.
        ceiling_clear = (np.isnan(self.ceiling) |
                         (np.isfinite(self.ceiling) &
                          (self.ceiling - self.elevation >= self.base_height_m)))
        self.valid = (np.isfinite(self.cost) & (self.cost > 0) &
                      (self.cost < cost_barrier) & np.isfinite(self.elevation) &
                      (self.elevation > -99) & ceiling_clear)
        if not np.any(self.valid):
            raise ValueError('tomogram has no traversable cells')
        self.shape = self.cost.shape
        self.offset = np.array([self.shape[1] // 2, self.shape[2] // 2])

    def xy_index(self, x, y):
        ij = np.rint((np.array([x, y]) - self.center) / self.resolution).astype(int) + self.offset
        return int(ij[0]), int(ij[1])

    def select(self, x, y, z):
        ix, iy = self.xy_index(x, y)
        if not (0 <= ix < self.shape[1] and 0 <= iy < self.shape[2]):
            raise ValueError('pose lies outside tomogram')
        layers = np.flatnonzero(self.valid[:, ix, iy])
        if len(layers) == 0:
            raise ValueError('pose is not on a traversable tomogram cell')
        # z describes the robot base, which sits above the terrain surface.
        error = np.abs(self.elevation[layers, ix, iy] + self.base_height_m - z)
        layer = int(layers[int(np.argmin(error))])
        if error.min() > max(self.slice_dh, 0.6):
            raise ValueError('pose height does not match a traversable layer')
        return layer, ix, iy

    def xyz(self, state):
        layer, ix, iy = state
        return (self.center[0] + (ix - self.offset[0]) * self.resolution,
                self.center[1] + (iy - self.offset[1]) * self.resolution,
                float(self.elevation[state]) + self.base_height_m)

    def plan(self, start, goal):
        start_state = self.select(*start)
        goal_state = self.select(*goal)
        shape = self.shape
        def flat(state):
            return int(np.ravel_multi_index(state, shape))
        def unflat(index):
            return tuple(int(v) for v in np.unravel_index(index, shape))
        start_id, goal_id = flat(start_state), flat(goal_state)
        g_score = np.full(self.cost.size, np.inf, dtype=np.float64)
        parent = np.full(self.cost.size, -1, dtype=np.int32)
        closed = np.zeros(self.cost.size, dtype=bool)
        def heuristic(state):
            dx = (state[1] - goal_state[1]) * self.resolution
            dy = (state[2] - goal_state[2]) * self.resolution
            dz = float(self.elevation[state] - self.elevation[goal_state])
            return math.sqrt(dx * dx + dy * dy + dz * dz)
        g_score[start_id] = 0.0
        queue = [(heuristic(start_state), start_id)]
        while queue:
            _, current_id = heapq.heappop(queue)
            if closed[current_id]:
                continue
            if current_id == goal_id:
                states = []
                while current_id >= 0:
                    states.append(unflat(current_id))
                    current_id = int(parent[current_id])
                states.reverse()
                return [self.xyz(state) for state in states]
            closed[current_id] = True
            layer, ix, iy = unflat(current_id)
            neighbors = []
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    if dx == dy == 0:
                        continue
                    nx, ny = ix + dx, iy + dy
                    if not (0 <= nx < shape[1] and 0 <= ny < shape[2] and self.valid[layer, nx, ny]):
                        continue
                    if dx and dy and not (self.valid[layer, ix + dx, iy] and self.valid[layer, ix, iy + dy]):
                        continue
                    neighbors.append((layer, nx, ny))
            # Switch only at the same XY cell on touching adjacent surfaces.
            for other in (layer - 1, layer + 1):
                if 0 <= other < shape[0] and self.valid[other, ix, iy]:
                    neighbors.append((other, ix, iy))
            for candidate in neighbors:
                dz = float(self.elevation[candidate] - self.elevation[layer, ix, iy])
                if abs(dz) > self.max_step_m:
                    continue
                candidate_id = flat(candidate)
                if closed[candidate_id]:
                    continue
                horizontal = self.resolution * math.hypot(candidate[1] - ix, candidate[2] - iy)
                distance = math.hypot(horizontal, dz)
                step = distance + 0.01 * float(self.cost[candidate]) * self.resolution
                if candidate[0] != layer:
                    step += self.resolution * 0.25
                tentative = g_score[current_id] + step
                if tentative < g_score[candidate_id]:
                    g_score[candidate_id] = tentative
                    parent[candidate_id] = current_id
                    heapq.heappush(queue, (tentative + heuristic(candidate), candidate_id))
        raise ValueError('no traversable route between poses')
