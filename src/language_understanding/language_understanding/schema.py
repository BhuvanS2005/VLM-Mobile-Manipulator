"""Task JSON schema, normalisation and grounding guards (pure, no ROS, no LLM).

The LLM output is never trusted directly:
  1. it must validate against TASK_SCHEMA,
  2. values are normalised to the project vocabulary (synonyms -> canonical names),
  3. every colour / object / destination word must be grounded in the user's text
     (an attribute the user did not say is a hallucination -> removed and flagged),
  4. completeness rules decide ok / ambiguous / invalid and produce a clarification question.
"""
import copy
import json
import re

import jsonschema

ACTIONS = ['pick_and_place', 'pick', 'place', 'go_to', 'unknown']
TASK_SCHEMA = {
    'type': 'object',
    'additionalProperties': False,
    'required': ['action', 'target_object', 'destination', 'required_manipulation',
                 'verification_requirements', 'status', 'clarification'],
    'properties': {
        'action': {'type': 'string', 'enum': ACTIONS},
        'target_object': {
            'type': ['object', 'null'], 'additionalProperties': False,
            'required': ['type', 'color', 'attributes'],
            'properties': {
                'type': {'type': ['string', 'null']},
                'color': {'type': ['string', 'null']},
                'attributes': {'type': 'array', 'items': {'type': 'string'}},
            }},
        'destination': {
            'type': ['object', 'null'], 'additionalProperties': False,
            'required': ['type', 'attributes'],
            'properties': {
                'type': {'type': ['string', 'null']},
                'attributes': {'type': 'array', 'items': {'type': 'string'}},
            }},
        'required_manipulation': {'type': 'string', 'enum': ['grasp_and_place', 'grasp', 'none']},
        'verification_requirements': {'type': 'array', 'items': {'type': 'string'}},
        'status': {'type': 'string', 'enum': ['ok', 'ambiguous', 'invalid']},
        'clarification': {'type': ['string', 'null']},
    },
}

# canonical name -> words that may appear in user text
OBJECT_SYNONYMS = {
    'bottle': ['bottle', 'bottles', 'flask'],
    'box': ['box', 'boxes', 'cube', 'cubes', 'block', 'blocks', 'carton'],
    'cylinder': ['cylinder', 'cylinders', 'can', 'cans', 'tube', 'canister'],
}
COLOR_SYNONYMS = {
    'red': ['red'], 'blue': ['blue'], 'green': ['green'],
    'yellow': ['yellow'], 'orange': ['orange'], 'purple': ['purple', 'violet'],
    'black': ['black'], 'white': ['white'], 'pink': ['pink'], 'brown': ['brown'],
}
DESTINATION_SYNONYMS = {
    'placement_area': ['placement area', 'placement zone', 'drop area', 'drop zone',
                       'drop-off area', 'yellow area', 'place area', 'placing area'],
    'table': ['table', 'desk'],
    'shelf': ['shelf', 'shelves', 'rack'],
}
PICK_WORDS = ['pick', 'grab', 'take', 'fetch', 'get', 'bring', 'move', 'put', 'place', 'carry',
              'lift', 'transport', 'deliver']


def _words(text):
    return ' ' + re.sub(r'[^a-z0-9 ]+', ' ', text.lower()) + ' '


def _mentioned(text_w, phrases):
    return any(f' {p} ' in text_w for p in phrases)


def canonical(value, table):
    """Map a free-form value to a canonical key of `table`, or return the cleaned value."""
    if value is None:
        return None
    v = re.sub(r'[_\-]+', ' ', str(value).strip().lower())
    for key, syns in table.items():
        if v == key.replace('_', ' ') or v in syns:
            return key
    for key, syns in table.items():          # e.g. "red bottle" given as a type
        if any(f' {s} ' in f' {v} ' for s in syns):
            return key
    return v or None


def validate(task):
    jsonschema.validate(task, TASK_SCHEMA)


def object_phrase(task):
    """'red bottle' (for user messages)."""
    o = task.get('target_object') or {}
    parts = [p for p in (o.get('color'), o.get('type')) if p]
    return ' '.join(parts) if parts else 'requested object'


def destination_phrase(task):
    d = task.get('destination') or {}
    return (d.get('type') or 'requested destination').replace('_', ' ')


_STOP = r'(?:\s+(?:and|then|to|on|onto|in|into|at|from|please)\b|[.,!?]|$)'
_OBJ_RE = re.compile(r'\b(?:' + '|'.join(PICK_WORDS) + r')(?:\s+up)?(?:\s+me)?\s+(?:the|a|an|that|this)\s+'
                     r'([a-z][a-z ]*?)' + _STOP)
_DEST_RE = re.compile(r'\b(?:on|onto|in|into|to|at)\s+(?:(?:the|a|an)\s+)?([a-z][a-z0-9 ]*?)' + _STOP)
_NUMBER_WORDS = {'one': 1, 'two': 2, 'three': 3, 'four': 4, 'first': 1, 'second': 2, 'third': 3,
                 'fourth': 4}
_KINDS = r'(table|desk|shelf|rack)'


def destination_ref(text):
    """Explicit reference to ONE of several destinations of a type, from the user's words:
    'ref:N' (table 2 / table number two / the second table), 'ref:other' (the other table),
    'ref:left' / 'ref:right' (the table on the left / the right table). None if absent."""
    t = ' ' + re.sub(r'[^a-z0-9 ]+', ' ', text.lower()) + ' '
    m = re.search(_KINDS + r'\s+(?:number\s+|no\s+)?(\d+|one|two|three|four)\b', t)
    if m:
        v = m.group(2)
        return f'ref:{int(v) if v.isdigit() else _NUMBER_WORDS[v]}'
    m = re.search(r'\b(first|second|third|fourth)\s+' + _KINDS, t)
    if m:
        return f'ref:{_NUMBER_WORDS[m.group(1)]}'
    if re.search(r'\bother\s+' + _KINDS, t):
        return 'ref:other'
    m = re.search(_KINDS + r'\s+(?:on|to)\s+(?:the\s+)?(left|right)\b', t) or \
        re.search(r'\b(left|right)(?:\s+hand)?(?:\s+side)?\s+' + _KINDS, t)
    if m:
        side = m.group(2) if m.group(1) in ('table', 'desk', 'shelf', 'rack') else m.group(1)
        return f'ref:{side}'
    return None


def rule_extract(text):
    """Deterministic fallback: (object {type,color} or None, destination type or None) from text."""
    t = re.sub(r'\s+', ' ', text.lower().strip())
    obj = dest = None
    m = _OBJ_RE.search(t)
    if m:
        words = m.group(1).split()
        color = next((canonical(w, COLOR_SYNONYMS) for w in words
                      if canonical(w, COLOR_SYNONYMS) in COLOR_SYNONYMS), None)
        rest = ' '.join(w for w in words if canonical(w, COLOR_SYNONYMS) not in COLOR_SYNONYMS)
        rest = re.sub(r'\b(one|thing|object|item)\b', '', rest).strip()
        obj = {'type': canonical(rest, OBJECT_SYNONYMS) if rest else None, 'color': color,
               'attributes': []}
        if not obj['type'] and not obj['color']:
            obj = None
    for m in _DEST_RE.finditer(t):          # last "on/in/to the X" phrase is the destination
        cand = m.group(1).strip()
        if cand:
            dest = canonical(cand, DESTINATION_SYNONYMS)
    return obj, dest


_GO_RE = re.compile(
    r'^(?:please\s+|can you\s+|could you\s+)*(?:go|return|come|drive|move|head|navigate|get|reverse)'
    r'(?:\s+back)?(?:\s+to)?(?:\s+(?:the|your|my))?\s+'
    r'(home|origin|start(?:ing)?|initial|original|exact|own|first|where\s+you\s+(?:started|were))'
    r'(?:\s+(?:point|position|pose|location|place|spot))?\s*$|'
    r'^(?:please\s+)?(?:go|return|come|drive|move|head|navigate|get|reverse)(?:\s+back)?\s+to\s+your'
    r'\s+(?:place|position|spot|location|home)\s*$')


def navigation_intent(text):
    """'go back to the start / origin / home ...' -> a go_to task, matched deterministically (the
    language model never issues motion). None for anything mentioning an object."""
    t = re.sub(r'[^a-z ]+', ' ', text.lower()).strip()
    t = re.sub(r'\s+', ' ', t)
    if any(w in t.split() for words in OBJECT_SYNONYMS.values() for w in words):
        return None
    if not _GO_RE.match(t) and t not in ('go home', 'go back', 'come back', 'return'):
        return None
    return {'action': 'go_to', 'target_object': None,
            'destination': {'type': 'home', 'attributes': []}, 'required_manipulation': 'none',
            'verification_requirements': ['localization_ok', 'path_exists', 'final_position_verified'],
            'status': 'ok', 'clarification': None}


def _reply_parts(reply):
    """Words of a short reply -> (colour, object type, destination type, destination ref)."""
    t = re.sub(r'[^a-z0-9 ]+', ' ', reply.lower())
    words = t.split()
    color = next((canonical(w, COLOR_SYNONYMS) for w in words
                  if canonical(w, COLOR_SYNONYMS) in COLOR_SYNONYMS), None)
    otype = next((canonical(w, OBJECT_SYNONYMS) for w in words
                  if canonical(w, OBJECT_SYNONYMS) in OBJECT_SYNONYMS), None)
    _, dest = rule_extract(reply)
    if not dest:
        core = re.sub(r'\b(on|onto|in|into|to|at|the|a|an|put|place|it|please|number)\b', ' ', t)
        core = re.sub(r'\b\d+\b|\b(one|two|three|four)\b', ' ', core)
        core = re.sub(r'\s+', ' ', core).strip()
        c = canonical(core, DESTINATION_SYNONYMS) if core else None
        dest = c if c in DESTINATION_SYNONYMS else None
    return color, otype, dest, (destination_ref(reply) if dest else None)


def merge_clarification(prev_task, reply):
    """The robot asked a question (object / colour / destination missing) and the user answered
    with a short reply ('red box', 'placement area', 'table 2'): fill ONLY the missing parts from
    the reply's words (deterministic), keep everything already given. Returns the merged raw task
    (to be checked again by postprocess) or None if the reply adds nothing."""
    color, otype, dest, ref = _reply_parts(reply)
    t = copy.deepcopy(prev_task)
    changed = False
    obj = t.get('target_object') or {'type': None, 'color': None, 'attributes': []}
    if not obj.get('type') and otype:
        obj['type'], changed = otype, True
    if not obj.get('color') and color:
        obj['color'], changed = color, True
    if obj.get('type') or obj.get('color'):
        t['target_object'] = obj
    if not t.get('destination') and dest:
        t['destination'], changed = {'type': dest, 'attributes': [ref] if ref else []}, True
    if not changed:
        return None
    t['action'] = 'pick_and_place' if t.get('destination') else 'pick'
    t['required_manipulation'] = 'grasp_and_place' if t.get('destination') else 'grasp'
    t['status'], t['clarification'] = 'ok', None
    return t


def postprocess(raw_task, text):
    """Normalise + ground the LLM task against the user's text. Returns (task, issues).
    `task` is schema-valid; task['status'] / ['clarification'] reflect the final decision."""
    validate(raw_task)
    task = copy.deepcopy(raw_task)
    issues = []
    tw = _words(text)
    r_obj, r_dest = rule_extract(text)

    obj = task.get('target_object')
    if obj:
        obj['type'] = canonical(obj.get('type'), OBJECT_SYNONYMS)
        obj['color'] = canonical(obj.get('color'), COLOR_SYNONYMS)
        # grounding: the user must have said it
        if obj['color'] and not _mentioned(tw, COLOR_SYNONYMS.get(obj['color'], [obj['color']])):
            issues.append(f'colour "{obj["color"]}" not in command (removed)')
            obj['color'] = None
        if obj['type'] and not _mentioned(tw, OBJECT_SYNONYMS.get(obj['type'], [obj['type']])):
            issues.append(f'object "{obj["type"]}" not in command (removed)')
            obj['type'] = None
        obj['attributes'] = [a for a in obj.get('attributes', []) if _mentioned(tw, [a.lower()])]
        if not obj['type'] and not obj['color']:
            task['target_object'] = obj = None
    # fill what the model missed with the deterministic extraction (user's own words)
    if r_obj:
        if obj is None:
            task['target_object'] = obj = r_obj
            issues.append('object taken from text (model gave none)')
        else:
            for k in ('type', 'color'):
                if not obj.get(k) and r_obj.get(k):
                    obj[k] = r_obj[k]
                    issues.append(f'object {k} taken from text')

    dest = task.get('destination')
    if dest:
        dest['type'] = canonical(dest.get('type'), DESTINATION_SYNONYMS)
        if dest['type'] and not _mentioned(tw, DESTINATION_SYNONYMS.get(dest['type'], [dest['type']])):
            # keep unknown destination words only if grounded word-by-word
            if not all(_mentioned(tw, [w]) for w in dest['type'].split()):
                issues.append(f'destination "{dest["type"]}" not in command (removed)')
                dest['type'] = None
        dest['attributes'] = [a for a in dest.get('attributes', [])
                              if not a.startswith('ref:') and _mentioned(tw, [a.lower()])]
        if not dest['type']:
            task['destination'] = dest = None
    if dest is None and r_dest:
        task['destination'] = dest = {'type': r_dest, 'attributes': []}
        issues.append('destination taken from text (model gave none or an ungrounded one)')
    if dest is not None:
        ref = destination_ref(text)      # deterministic, from the user's own words only
        if ref:
            dest['attributes'].append(ref)

    # action from the structure (the LLM label is only a hint)
    if obj and dest:
        task['action'], task['required_manipulation'] = 'pick_and_place', 'grasp_and_place'
    elif obj and task['action'] in ('pick', 'pick_and_place') and not dest:
        task['action'] = 'pick_and_place' if task['action'] == 'pick_and_place' else 'pick'
        task['required_manipulation'] = 'grasp_and_place' if task['action'] == 'pick_and_place' \
            else 'grasp'

    reqs = []
    if obj:
        reqs += ['object_present', 'object_identity_unique']
    if dest:
        reqs += ['destination_present', 'destination_suitable']
    if task['action'] == 'pick_and_place':
        reqs += ['final_placement_verified']
    task['verification_requirements'] = reqs

    # completeness -> status + clarification
    status, question = 'ok', None
    if not _mentioned(tw, PICK_WORDS) and not obj:
        status, question = 'invalid', ('I can only pick up and place objects. Please tell me which '
                                       'object to move and where to put it.')
    elif not obj:
        status, question = 'ambiguous', 'Which object should I pick up?'
    elif not obj.get('type'):
        status, question = 'ambiguous', (f'Which {obj["color"]} object do you mean '
                                         f'(bottle, box or cylinder)?')
    elif not dest:   # every task ends with a placement: a destination is required
        status, question = 'ambiguous', f'Where should I place the {object_phrase(task)}?'
    elif task['action'] not in ('pick', 'pick_and_place'):
        status, question = 'ambiguous', f'What should I do with the {object_phrase(task)}?'
    task['status'], task['clarification'] = status, question
    validate(task)
    return task, issues


def parse_llm_json(content):
    """Extract the first JSON object from model output."""
    content = content.strip()
    try:
        return json.loads(content)
    except json.JSONDecodeError:
        m = re.search(r'\{.*\}', content, re.S)
        if not m:
            raise
        return json.loads(m.group(0))
