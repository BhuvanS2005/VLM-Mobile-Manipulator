"""Pure (ROS-free) multi-observation tracker for objects and surfaces.

A track accumulates observations (same colour / surface type, nearest within assoc distance).
Negative evidence: if a track's position is in view and unoccluded but nothing matches it for
`absence_timeout_s`, the track is deleted (the object was removed).
"""
from collections import Counter, deque
from dataclasses import dataclass, field
import itertools

import numpy as np


@dataclass
class Track:
    id: str
    key: str                       # colour (objects) or surface type (surfaces)
    first_seen: float
    last_seen: float
    positions: deque
    type_votes: Counter = field(default_factory=Counter)
    color_confs: deque = field(default_factory=lambda: deque(maxlen=20))
    n_obs: int = 0
    last_obs: object = None        # latest raw observation
    depth_valid: bool = True
    in_view: bool = False
    unseen_since: float = None     # time it first went undetected while in view
    reliable_pos: bool = False     # positions come from frames with a (nearly) still camera

    @property
    def position(self):
        return np.median(np.array(self.positions), axis=0)

    @property
    def position_std(self):
        p = np.array(self.positions)
        return float(np.linalg.norm(p.std(axis=0))) if len(p) > 1 else float('inf')

    @property
    def object_type(self):
        if not self.type_votes:
            return 'unknown'
        return self.type_votes.most_common(1)[0][0]

    @property
    def type_confidence(self):
        total = sum(self.type_votes.values())
        return self.type_votes[self.object_type] / total if total else 0.0

    @property
    def color_confidence(self):
        return float(np.mean(self.color_confs)) if self.color_confs else 0.0


class Tracker:
    def __init__(self, assoc_distance, history, absence_timeout_s, id_prefix=''):
        self.assoc = assoc_distance
        self.history = history
        self.absence_timeout = absence_timeout_s
        self.tracks = {}
        self._ids = itertools.count(1)
        self.prefix = id_prefix

    def update(self, now, observations, visibility, held_id=None):
        """observations: list of dicts {key, position (3,), type (opt), color_conf (opt),
        depth_valid, raw, near_gripper (opt), no_type_vote (opt)}.
        visibility(position) -> 'visible' | 'occluded' | 'out_of_view'.
        Observations without a valid position (missing depth) never create/move tracks.
        held_id: track in the gripper. A same-colour observation at the gripper belongs to it (its
        position follows the gripper) but casts NO type vote (fingers cover the object) and never
        creates a new track; the held track is not deleted by negative evidence."""
        matched = set()
        held = self.tracks.get(held_id) if held_id else None
        for obs in observations:
            if not obs.get('depth_valid', True) or obs.get('position') is None:
                continue
            if held_id and obs.get('near_gripper') and (held is None or obs['key'] == held.key):
                if held is None or held.id in matched:
                    continue          # the held object: never a new track
                held.positions.append(np.asarray(obs['position'], float))
                held.last_seen, held.n_obs, held.unseen_since = now, held.n_obs + 1, None
                matched.add(held.id)
                continue
            best, best_d = None, self.assoc
            for t in self.tracks.values():
                if t.key != obs['key'] or t.id in matched:
                    continue
                d = np.linalg.norm(t.position[:2] - np.asarray(obs['position'])[:2])
                if d < best_d:
                    best, best_d = t, d
            if best is None and obs.get('no_new_track'):
                continue              # arm working here: existing tracks only (no fragments)
            if best is None:
                tid = f'{self.prefix}{obs.get("name", obs["key"])}_{next(self._ids)}'
                best = Track(tid, obs['key'], now, now, deque(maxlen=self.history))
                self.tracks[tid] = best
            # positions from a moving camera (image/TF time skew) only seed a track; once a still-
            # camera position exists, moving-camera positions are not added (presence still counts)
            reliable = obs.get('position_reliable', True)
            if reliable and not best.reliable_pos:
                best.positions.clear()
                best.reliable_pos = True
            if reliable or not best.reliable_pos:
                best.positions.append(np.asarray(obs['position'], float))
            best.last_seen = now
            best.n_obs += 1
            best.last_obs = obs.get('raw')
            best.depth_valid = True
            if obs.get('type') and not obs.get('no_type_vote'):
                best.type_votes[obs['type']] += 1
            if obs.get('color_conf') is not None:
                best.color_confs.append(obs['color_conf'])
            best.unseen_since = None
            matched.add(best.id)
        for tid in list(self.tracks):
            t = self.tracks[tid]
            vis = visibility(t.position)
            t.in_view = vis == 'visible'
            if tid in matched or not t.in_view or tid == held_id:
                if tid not in matched:
                    t.unseen_since = None    # occluded / out of view: no negative evidence
                continue
            t.unseen_since = t.unseen_since if t.unseen_since is not None else now
            if now - t.unseen_since >= self.absence_timeout:
                del self.tracks[tid]
        return matched

    def merge_duplicates(self, min_dist):
        """Two tracks of the same key closer than min_dist are one physical thing (seen as two regions
        in one frame, e.g. partly occluded). Keeps the better-observed track and folds the other's
        evidence into it. Returns [(kept, removed)]. Surfaces: 0.30 m. Objects: only below the
        smallest object width (0.045 m), so two real objects close together stay two tracks."""
        merged = []
        for a in sorted(self.tracks.values(), key=lambda t: -t.n_obs):
            if a.id not in self.tracks:
                continue
            for b in list(self.tracks.values()):
                if b.id == a.id or b.key != a.key:
                    continue
                if np.linalg.norm(a.position[:2] - b.position[:2]) < min_dist:
                    a.n_obs += b.n_obs
                    a.type_votes.update(b.type_votes)
                    a.first_seen, a.last_seen = min(a.first_seen, b.first_seen), max(a.last_seen, b.last_seen)
                    del self.tracks[b.id]
                    merged.append((a.id, b.id))
        return merged

    def relocate(self, track_id, xyz, now):
        """The held object was released at xyz: the track continues there (keeps id + votes)."""
        t = self.tracks.get(track_id)
        if t is None:
            return False
        t.positions.clear()
        t.positions.append(np.asarray(xyz, float))
        t.reliable_pos, t.unseen_since, t.last_seen = False, None, now
        return True

    def mark_depth_missing(self, key, now):
        """A detection of this key had no usable depth this frame (reported, not localised)."""
        for t in self.tracks.values():
            if t.key == key and t.in_view:
                t.depth_valid = False
