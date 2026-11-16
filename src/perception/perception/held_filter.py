"""Perception side of the held flag (pure, unit-tested): the track in the gripper, or None.
The flag expires `ttl_s` after the last message (publisher stopped/crashed -> votes resume)."""
import json


class HeldFilter:
    def __init__(self, ttl_s=3.0):
        self.ttl = ttl_s
        self.track_id, self.rx = None, None
        self.arm_busy, self.work = False, None
        self.release = None         # (track_id, xyz) to apply once
        self._last_release = None

    def on_message(self, text, now):
        try:
            d = json.loads(text)
        except (TypeError, ValueError):
            return
        self.track_id = d.get('track_id') or None if d.get('holding') else None
        self.arm_busy = bool(d.get('arm_busy'))
        rel = d.get('released_at')
        if isinstance(rel, dict) and rel.get('track_id') and rel != self._last_release:
            self._last_release = rel                     # republished every second: apply once
            self.release = (rel['track_id'], [float(v) for v in rel['xyz']])
        w = d.get('work')
        self.work = [float(v) for v in w] if isinstance(w, list) and len(w) == 3 else None
        self.rx = now

    def pop_release(self):
        r, self.release = self.release, None
        return r

    def fresh(self, now):
        return self.rx is not None and 0.0 <= now - self.rx <= self.ttl

    def busy(self, now):
        """(arm_busy, work point or None); expired messages -> not busy."""
        if not self.fresh(now) or not self.arm_busy:
            return False, None
        return True, self.work

    def active(self, now):
        if self.track_id is None or self.rx is None or now - self.rx > self.ttl or now < self.rx:
            return None
        return self.track_id


def dist_to_path(p, tcp, work):
    """Distance from point p to the gripper's path: the segment TCP -> work point (or the TCP)."""
    import numpy as np
    p, a = np.asarray(p, float), np.asarray(tcp, float)
    if work is None:
        return float(np.linalg.norm(p - a))
    b = np.asarray(work, float)
    ab = b - a
    t = float(np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-9), 0.0, 1.0))
    return float(np.linalg.norm(p - (a + t * ab)))
