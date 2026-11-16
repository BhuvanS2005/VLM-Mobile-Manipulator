"""Which perception track is in the gripper (pure, unit-tested).

The grasp server sets it when the fingers close on a track and clears it on release, on any
failure or cancel, and it starts empty on (re)start. It is published on /manipulation/held every
second; perception (perception.held_filter) treats it as expired if it stops arriving, so a crashed
or stuck publisher can never block type votes.
"""
import json


class HeldFlag:
    def __init__(self):
        self.track_id = ''          # empty on start / restart
        self.reason = 'start'
        self.released_at = None     # [x, y, z] map of the released object (on the clearing message)
        # arm away from its observe pose (pick approach .. carry .. place .. retreat): perception
        # casts no type votes near the gripper's path (TCP -> work point) while this is set
        self.arm_busy = False
        self.work = None            # [x, y, z] map: grasp / place point, None while carrying

    def busy(self, work=None):
        self.arm_busy, self.work = True, (None if work is None else [float(v) for v in work])

    def idle(self, reason):
        """Arm back at the observe pose, or any failure / cancel: votes resume."""
        self.arm_busy, self.work = False, None
        if not self.track_id:
            self.reason = reason

    def grasping(self, track_id):
        self.track_id, self.reason = str(track_id), 'gripper closing on the object'
        self.released_at = None

    def clear(self, reason, released_at=None):
        """released_at: where the object now stands (release on a surface) -> perception moves
        the held track there, so the placed object keeps its id and its pre-grasp type votes."""
        self.released_at = (None if released_at is None else
                            {'track_id': self.track_id, 'xyz': [float(v) for v in released_at]})
        self.track_id, self.reason = '', reason

    @property
    def holding(self):
        return bool(self.track_id)

    def message(self, now):
        return json.dumps({'holding': self.holding, 'track_id': self.track_id,
                           'arm_busy': self.arm_busy, 'work': self.work,
                           'released_at': self.released_at,
                           'reason': self.reason, 'stamp': now})
