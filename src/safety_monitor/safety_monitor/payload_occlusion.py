"""Gazebo RGB check for a large, nearly uniform load covering the drive view."""
import numpy as np

_REQUIRED_FRAMES = 3
_DOMINANT_FRACTION = 0.85


def covered_drive_view(rgb):
    """Look for a single surface across the central drive region, not the forks at the bottom."""
    h, w = rgb.shape[:2]
    region = rgb[h // 4:3 * h // 4:4, w // 4:3 * w // 4:4]
    if not region.size:
        return False
    # Compare to the median colour instead of using a fixed carton colour.
    pixels = region.reshape(-1, 3).astype(np.int16)
    median = np.median(pixels, axis=0)
    return bool(np.mean(np.max(np.abs(pixels - median), axis=1) <= 12) >= _DOMINANT_FRACTION)


class PayloadOcclusion:
    def __init__(self):
        self.active = False
        self.consecutive = 0

    def update(self, rgb, load_possible):
        covered = (load_possible or self.active) and covered_drive_view(rgb)
        if covered == self.active:
            self.consecutive = 0
        else:
            self.consecutive += 1
            if self.consecutive >= _REQUIRED_FRAMES:
                self.active = covered
                self.consecutive = 0
        return self.active

    def interrupt(self):
        # A missing frame breaks consecutive evidence but cannot clear a stop.
        self.consecutive = 0
