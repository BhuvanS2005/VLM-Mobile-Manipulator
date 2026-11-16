"""Task consistency verification (pure, no ROS): decides whether a parsed task can be executed
with the CURRENT perception state. Never substitutes objects; never guesses identity.

Inputs are plain dicts (converted from mm_interfaces messages by the node), so this module is
unit-testable with synthetic data. Times are seconds (sim time).
"""
import math
from dataclasses import dataclass, field

try:
    from navigation.geometry import free_place_spots
except ImportError:          # unit tests put src/navigation on sys.path themselves
    free_place_spots = None

MSG_OBJECT_MISSING = ('The {obj} is not present in the environment. '
                      'Please check the environment and try again.')
MSG_DEST_MISSING = ('The requested destination is not present in the environment. '
                    'Please check the environment and try again.')

DEFAULT_CFG = {
    'object': {'memory_max_age_s': 1800.0, 'min_observations': 5, 'min_type_confidence': 0.7, 'min_color_confidence': 0.6,
               'max_position_std': 0.06, 'max_age_s': 120.0, 'competitor_max_age_s': 120.0},
    'destination': {'types': ['placement_area', 'table', 'shelf'], 'min_observations': 3,
                    'max_age_s': 600.0, 'min_area': 0.15, 'height_range': [0.25, 0.80],
                    'min_free_radius': 0.06},
    'place_spot': {'place_radius': 0.035, 'object_gap': 0.03, 'finger_half_span': 0.074,
                   'finger_gap': 0.02, 'lateral_margin': 0.05, 'inset': 0.15, 'step': 0.05,
                   'end_margin': 0.15},
}

# verification status -> task state
STATE_FOR = {'FOUND': 'TASK_VALID', 'NOT_REQUIRED': 'TASK_VALID',
             'NOT_FOUND': 'TASK_INVALID', 'UNSUITABLE': 'TASK_INVALID',
             'AMBIGUOUS': 'WAITING_FOR_USER', 'UNCERTAIN': 'WAITING_FOR_USER',
             'STALE': 'WAITING_FOR_USER', 'PERCEPTION_UNAVAILABLE': 'FAILED'}


@dataclass
class Result:
    status: str
    message: str = ''
    id: str = ''
    reasons: list = field(default_factory=list)
    candidates: list = field(default_factory=list)   # ids considered
    choices: list = field(default_factory=list)      # [{id, label, x, y}] when the user must pick

    @property
    def ok(self):
        return self.status in ('FOUND', 'NOT_REQUIRED')

    @property
    def state(self):
        return STATE_FOR[self.status]

    def as_dict(self):
        return {'status': self.status, 'message': self.message, 'id': self.id,
                'reasons': self.reasons, 'candidates': self.candidates, 'choices': self.choices,
                'state': self.state}


def _phrase(target):
    parts = [p for p in (target.get('color'), target.get('type')) if p]
    return ' '.join(parts) if parts else 'requested object'


def _plural(word):
    return word + ('es' if word.endswith(('x', 's')) else 's')


def _describe(o):
    return f'{o["color"]} {o["object_type"]} at ({o["x"]:.2f}, {o["y"]:.2f})'


def object_quality(o, now, c):
    """List of reasons why a track is not good enough (empty list = qualifies)."""
    r = []
    age = now - o['last_seen']
    if age > c['max_age_s']:
        r.append(f'stale: last seen {age:.0f} s ago')
    if o['n_observations'] < c['min_observations']:
        r.append(f'only {o["n_observations"]} observations (need {c["min_observations"]})')
    if o['position_std'] > c['max_position_std']:
        r.append(f'inconsistent position (std {o["position_std"]:.3f} m)')
    if o['type_confidence'] < c['min_type_confidence']:
        r.append(f'type uncertain ({o["type_confidence"]:.2f})')
    if o['color_confidence'] < c['min_color_confidence']:
        r.append(f'colour uncertain ({o["color_confidence"]:.2f})')
    if not o.get('depth_valid', True):
        r.append('missing depth in the latest view')
    return r


def verify_object(task, objects, now, cfg=None, allow_memory=False):
    """allow_memory: an object seen in the survey but not recently (only 'stale', every other check
    passes, within memory_max_age_s) is accepted as REMEMBERED so the robot can go there - the
    executor re-confirms it with fresh observations (allow_memory=False) before any grasp."""
    c = (cfg or DEFAULT_CFG)['object']
    target = task.get('target_object')
    if not target:
        return Result('NOT_REQUIRED')
    phrase = _phrase(target)
    want_type, want_color = target.get('type'), target.get('color')

    def type_ok(o):
        return want_type is None or o['object_type'] == want_type

    def color_ok(o):
        return want_color is None or o['color'] == want_color

    matches = [o for o in objects if type_ok(o) and color_ok(o)]
    qualified, weak = [], []
    for o in matches:
        q = object_quality(o, now, c)
        (weak if q else qualified).append((o, q))
    # same colour, type not settled but compatible: could be the requested object
    # (a confidently different type, e.g. a red box when a red bottle is requested, is not one)
    competitors = [o for o in objects if color_ok(o) and not type_ok(o)
                   and (o['object_type'] == 'unknown'
                        or o['type_confidence'] < c['min_type_confidence'])
                   and now - o['last_seen'] <= c['competitor_max_age_s']]
    ids = [o['id'] for o in matches + competitors]

    # a second, not yet confirmed (but recent, repeatedly seen) matching track also blocks identity
    weak_rivals = [w for w, q in weak if not any('stale' in x for x in q) and w['n_observations'] >= 2]
    if len(qualified) > 1 or (qualified and (competitors or weak_rivals)):
        cands = [o for o, _ in qualified] + [o for o, _ in weak] + competitors
        kinds = _plural(want_type) if want_type else 'objects'
        return Result('AMBIGUOUS',
                      f'I can see {len(cands)} {kinds} that could be the {phrase}: '
                      + '; '.join(_describe(o) for o in cands)
                      + '. Please specify which one.', reasons=['identity not unique'],
                      candidates=ids)
    if len(qualified) == 1:
        o = qualified[0][0]
        return Result('FOUND', f'The {phrase} was found.', id=o['id'], candidates=ids)
    if competitors:
        return Result('UNCERTAIN',
                      f'I see a {want_color or ""} object that may be the {phrase}, but I cannot '
                      f'confirm its type. Please check the environment and try again.'.replace('  ', ' '),
                      reasons=['type of a matching-colour object not confirmed'], candidates=ids)
    if weak:
        reasons = sorted({x for _, q in weak for x in q})
        if all(any('stale' in x for x in q) for _, q in weak):
            age = min(now - o['last_seen'] for o, _ in weak)
            only_stale = [o for o, q in weak if all('stale' in x for x in q)]
            if (allow_memory and len(weak) == 1 and only_stale
                    and age <= c.get('memory_max_age_s', 1800.0)):
                o = only_stale[0]
                return Result('FOUND', f'I last saw the {phrase} {age:.0f} seconds ago at '
                                       f'({o["x"]:.2f}, {o["y"]:.2f}); I will confirm it when I get there.',
                              id=o['id'], candidates=ids, reasons=[f'remembered: last seen {age:.0f} s ago'])
            return Result('STALE', f'I last saw the {phrase} {age:.0f} seconds ago and cannot '
                                   f'confirm it now. Please check the environment and try again.',
                          reasons=reasons, candidates=ids)
        return Result('UNCERTAIN', f'I cannot confirm the {phrase} reliably ({reasons[0]}). '
                                   f'Please check the environment and try again.',
                      reasons=reasons, candidates=ids)
    others = sorted({f'{o["color"]} {o["object_type"]}' for o in objects})
    return Result('NOT_FOUND', MSG_OBJECT_MISSING.format(obj=phrase),
                  reasons=[f'no matching object observed; observed: {others or "nothing"}'])


def number_surfaces(cands):
    """Stable, sensor-based numbering of surfaces of one type: south to north (map y), then x.
    'table 1' is the southernmost observed table. Returns [(number, surface)]."""
    return list(enumerate(sorted(cands, key=lambda s: (round(s['y'], 1), s['x'])), start=1))


def _label(name, n, s):
    return f'{name} {n}'


def _objects_on(s, objects):
    return [(o['x'], o['y'], 0.035) for o in objects
            if abs(o['x'] - s['x']) <= s.get('sx', 0) / 2 + 0.02 and
            abs(o['y'] - s['y']) <= s.get('sy', 0) / 2 + 0.02 and
            abs(o['z'] - s['z']) < 0.30]


def verify_destination(task, surfaces, now, cfg=None, context=None):
    """context: {'object_xy': (x, y) of the verified object, 'robot_pose': (x, y, yaw),
    'objects': [object dicts]} - used for 'the other table', left/right and free space."""
    cfg = cfg or DEFAULT_CFG
    c = cfg['destination']
    ctx = context or {}
    dest = task.get('destination')
    if not dest:
        return Result('NOT_REQUIRED')
    dtype = dest.get('type')
    name = (dtype or 'destination').replace('_', ' ')
    attrs = dest.get('attributes') or []
    ref = next((a[4:] for a in attrs if a.startswith('ref:')), None)
    chosen = next((a[3:] for a in attrs if a.startswith('id:')), None)
    if dtype not in c['types']:
        return Result('NOT_FOUND', MSG_DEST_MISSING,
                      reasons=[f'"{name}" is not a destination type that can be observed'])
    cands = [s for s in surfaces if s['surface_type'] == dtype]
    if not cands:
        return Result('NOT_FOUND', MSG_DEST_MISSING, reasons=[f'no {name} observed'])
    recent = [s for s in cands if now - s['last_seen'] <= c['max_age_s']]
    if not recent:
        age = min(now - s['last_seen'] for s in cands)
        return Result('STALE', f'I last saw the {name} {age:.0f} seconds ago and cannot confirm it '
                               f'now. Please check the environment and try again.',
                      candidates=[s['id'] for s in cands])
    lo, hi = c['height_range']

    def qualified(s):         # only well-observed, real surfaces get a number (a brief, partial
        return (s['n_observations'] >= c['min_observations'] and s['area'] >= c['min_area']
                and lo <= s['z'] <= hi)        # track must not shift 'table 1' / 'table 2')
    numbered = number_surfaces([s for s in recent if qualified(s)])
    if not numbered:
        numbered = number_surfaces(recent)     # nothing qualifies: fall through to UNCERTAIN
    labels = {s['id']: _label(name, n, s) for n, s in numbered}
    for s in recent:
        labels.setdefault(s['id'], f'{name} (partly seen)')

    order = {s['id']: n for n, s in numbered}

    def choices(lst):           # always in numbered order (table 1, table 2, ...)
        return [{'id': s['id'], 'label': labels[s['id']], 'x': round(s['x'], 2),
                 'y': round(s['y'], 2)} for s in sorted(lst, key=lambda s: order.get(s['id'], 99))]
    why = ''
    # ---- which surface(s) did the user mean?
    if chosen:
        sel = [s for s in recent if s['id'] == chosen]
        if not sel:
            return Result('NOT_FOUND', MSG_DEST_MISSING,
                          reasons=[f'the chosen {name} ({chosen}) is no longer observed'])
        why = f'chosen by the user ({labels[chosen]})'
    elif ref and ref.isdigit():
        n = int(ref)
        if n > len(numbered):
            return Result('NOT_FOUND', MSG_DEST_MISSING,
                          reasons=[f'"{name} {n}" requested, only {len(numbered)} {name}(s) '
                                   f'observed (numbered south to north)'])
        sel = [numbered[n - 1][1]]
        why = f'"{name} {n}" requested; {len(numbered)} {_plural(name)} numbered south to north: ' + \
              ', '.join(f'{n_} at ({t["x"]:.1f}, {t["y"]:.1f})' for n_, t in numbered)
    elif ref == 'other':
        oxy = ctx.get('object_xy')
        support = None
        if oxy is not None:
            support = next((s for s in recent if abs(oxy[0] - s['x']) <= s.get('sx', 0) / 2 + 0.05
                            and abs(oxy[1] - s['y']) <= s.get('sy', 0) / 2 + 0.05), None)
        if support is None:
            return Result('AMBIGUOUS', f'I cannot tell which {name} is "the other {name}". '
                                       f'Please choose one.', reasons=['object not on a ' + name],
                          candidates=[s['id'] for s in recent], choices=choices(recent))
        sel = [s for s in recent if s is not support]
        if not sel:
            return Result('NOT_FOUND', MSG_DEST_MISSING,
                          reasons=[f'no {name} other than the one the object stands on'])
        why = f'"the other {name}" requested (the object stands on {labels[support["id"]]})'
    elif ref in ('left', 'right'):
        rp = ctx.get('robot_pose')
        if rp is None:
            return Result('AMBIGUOUS', f'I cannot tell which {name} is on the {ref}. Please choose '
                                       f'one.', reasons=['robot pose unknown'],
                          candidates=[s['id'] for s in recent], choices=choices(recent))
        rx, ry, ryaw = rp

        def lateral(s):           # + = left of the robot
            dx, dy = s['x'] - rx, s['y'] - ry
            return -math.sin(ryaw) * dx + math.cos(ryaw) * dy
        best = (max if ref == 'left' else min)(recent, key=lateral)
        sel = [best]
        why = f'"the {name} on the {ref}" requested (as seen from the robot at ' \
              f'({rx:.1f}, {ry:.1f}))'
    else:
        sel = recent
    # ---- is it observed well enough and suitable?
    good, reasons = [], []
    for s in sel:
        r = []
        if s['n_observations'] < c['min_observations']:
            r.append(f'only {s["n_observations"]} observations')
        if s['area'] < c['min_area']:
            r.append(f'observed area {s["area"]:.2f} m^2 too small')
        if not lo <= s['z'] <= hi:
            r.append(f'height {s["z"]:.2f} m outside the reachable range {lo}-{hi} m')
        (reasons.extend(r) if r else good.append(s))
    if not good:
        if any('height' in r for r in reasons):
            return Result('UNSUITABLE', f'The {name} is not suitable for placement '
                                        f'(out of reach).', reasons=reasons,
                          candidates=[s['id'] for s in sel])
        return Result('UNCERTAIN', f'I cannot confirm the {name} reliably. Please check the '
                                   f'environment and try again.', reasons=reasons,
                      candidates=[s['id'] for s in sel])
    bare = not chosen and not ref
    if bare and good and len(recent) > len(good):
        # more than one seen, only some confirmed: still ask - never pick the confirmed one silently
        cands = good + [s for s in recent if s not in good]
        return Result('AMBIGUOUS', f'I can see {len(cands)} {_plural(name)} ({len(cands) - len(good)} only '
                                   f'partly seen). Which one should I use? ' + '; '.join(
                                       f'{labels[s["id"]]} at ({s["x"]:.2f}, {s["y"]:.2f})' for s in cands) + '.',
                      reasons=['destination not unique (partly seen candidates)'],
                      candidates=[s['id'] for s in cands], choices=choices(cands))
    if len(good) > 1:
        return Result('AMBIGUOUS', f'I can see {len(good)} {_plural(name)}. Which one should I '
                                   f'use? ' + '; '.join(f'{labels[s["id"]]} at ({s["x"]:.2f}, '
                                                        f'{s["y"]:.2f})' for s in good) + '.',
                      reasons=['destination not unique'], candidates=[s['id'] for s in good],
                      choices=choices(good))
    s = good[0]
    label = labels[s['id']] if len(numbered) > 1 else name
    # ---- free space for the object + open gripper on some edge
    if free_place_spots is not None and 'sx' in s:
        spots = free_place_spots((s['x'], s['y']), (s['sx'], s['sy']),
                                 _objects_on(s, ctx.get('objects') or []), cfg['place_spot'])
        if not spots:
            return Result('UNSUITABLE', f'The {label} has no free space for placing the object.',
                          id=s['id'], reasons=['no edge spot with clearance for the object and '
                                               'the open gripper'])
    elif s['free_spot_radius'] < c['min_free_radius']:
        return Result('UNSUITABLE', f'The {label} has no free space for placing the object.',
                      id=s['id'], reasons=[f'largest free spot radius {s["free_spot_radius"]:.3f} m'])
    subject = f'The {label}' if label == name else label[:1].upper() + label[1:]   # 'Table 2'
    msg = f'{subject} at ({s["x"]:.2f}, {s["y"]:.2f}) is available' + (f' ({why}).' if why else '.')
    return Result('FOUND', msg, id=s['id'], candidates=[s['id']], reasons=[why] if why else [])


def verify(task, objects, surfaces, now, cfg=None, scope='all', context=None):
    """Object first, then destination. Returns (object_result, destination_result, summary).
    scope 'object_fresh': the object must be seen recently (re-confirmation before a grasp)."""
    if scope == 'object_fresh':
        return verify_object(task, objects, now, cfg), Result('NOT_REQUIRED'), verify_object(task, objects, now, cfg)
    obj = verify_object(task, objects, now, cfg, allow_memory=True) if scope in ('all', 'object') \
        else Result('NOT_REQUIRED')
    if scope == 'all' and not obj.ok:
        return obj, Result('NOT_REQUIRED', reasons=['not checked: object failed']), obj
    ctx = dict(context or {})
    ctx.setdefault('objects', objects)
    if 'object_xy' not in ctx:      # the verified object (for "the other table")
        o = verify_object(task, objects, now, cfg, allow_memory=True)
        hit = next((x for x in objects if x['id'] == o.id), None)
        ctx['object_xy'] = (hit['x'], hit['y']) if hit else None
    dst = verify_destination(task, surfaces, now, cfg, ctx) if scope in ('all', 'destination') \
        else Result('NOT_REQUIRED')
    summary = dst if not dst.ok else obj
    if obj.ok and dst.ok:
        parts = [r.message for r in (obj, dst) if r.status == 'FOUND']
        summary = Result('FOUND', ' '.join(parts) or 'Task verified.')
    return obj, dst, summary
