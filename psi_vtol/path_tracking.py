"""Track an ordered polyline in local north/east metres."""
import numpy as np


class PolylineTracker:
    def __init__(self, points):
        self.track = np.asarray(points, dtype=float)
        if (self.track.ndim != 2 or self.track.shape[1] != 2 or len(self.track) < 2
                or not np.isfinite(self.track).all()):
            raise ValueError("a track needs at least two finite north/east points")
        self.segments = np.diff(self.track, axis=0)
        self.lengths = np.linalg.norm(self.segments, axis=1)
        self.stations = np.r_[0.0, np.cumsum(self.lengths)]
        if self.stations[-1] == 0:
            raise ValueError("the track length must be positive")
        self.progress = 0.0

    @property
    def remaining(self):
        return float(self.stations[-1] - self.progress)

    def point_ahead(self, position, lookahead, leg_index=None):
        """Project onto the current leg or a local window of a sampled curve."""
        if leg_index is None:
            last = len(self.segments)
            lo = min(last - 1, max(0, np.searchsorted(self.stations, self.progress - 5.0) - 1))
            hi = min(last, max(lo + 1, np.searchsorted(self.stations, self.progress + 2 * lookahead)))
        else:
            lo, hi = leg_index, leg_index + 1
            last = hi
        segment = self.segments[lo:hi]
        lengths = self.lengths[lo:hi]
        delta = position[:2] - self.track[lo:hi]
        projection = np.sum(delta * segment, axis=1)
        fraction = np.clip(np.divide(projection, lengths**2, out=np.zeros_like(lengths), where=lengths > 0), 0, 1)
        nearest = np.argmin(np.linalg.norm(delta - fraction[:, None] * segment, axis=1))
        station = self.stations[lo + nearest] + fraction[nearest] * lengths[nearest]
        self.progress = max(self.progress, station)
        target = self.progress + lookahead
        if target >= self.stations[last]:
            return self.track[last]
        index = np.searchsorted(self.stations, target, side="right") - 1
        return self.track[index] + (target - self.stations[index]) / self.lengths[index] * self.segments[index]
