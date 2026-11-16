"""Task state machine (pure). Motion is only allowed in states reached through TASK_VALID."""

STATES = ['IDLE', 'RECEIVED', 'INTERPRETING', 'VERIFYING_OBJECT', 'VERIFYING_DESTINATION',
          'TASK_VALID', 'TASK_INVALID', 'WAITING_FOR_USER', 'NAVIGATING', 'APPROACHING',
          'MANIPULATING', 'PLACING', 'COMPLETED', 'FAILED', 'CANCELLED']
TERMINAL = {'TASK_INVALID', 'WAITING_FOR_USER', 'COMPLETED', 'FAILED', 'CANCELLED'}
MOTION_STATES = {'NAVIGATING', 'APPROACHING', 'MANIPULATING', 'PLACING'}

_ANY_ACTIVE_EXIT = {'FAILED', 'CANCELLED'}
TRANSITIONS = {
    'IDLE': {'RECEIVED'},
    'RECEIVED': {'INTERPRETING'},
    'INTERPRETING': {'VERIFYING_OBJECT', 'TASK_INVALID', 'WAITING_FOR_USER'},
    'VERIFYING_OBJECT': {'VERIFYING_DESTINATION', 'TASK_VALID', 'TASK_INVALID', 'WAITING_FOR_USER',
                         'VERIFYING_OBJECT'},     # progress while searching the room (M11)
    'VERIFYING_DESTINATION': {'TASK_VALID', 'TASK_INVALID', 'WAITING_FOR_USER'},
    # RECEIVED: a verified task that has not started moving may be superseded by a new command
    'TASK_VALID': {'NAVIGATING', 'APPROACHING', 'MANIPULATING', 'RECEIVED'},
    'NAVIGATING': {'APPROACHING', 'PLACING', 'NAVIGATING'},
    'APPROACHING': {'MANIPULATING', 'NAVIGATING', 'TASK_INVALID', 'WAITING_FOR_USER'},
    'MANIPULATING': {'NAVIGATING', 'PLACING', 'MANIPULATING'},
    'PLACING': {'COMPLETED'},
}
for s in list(TRANSITIONS):
    if s not in ('IDLE',):
        TRANSITIONS[s] = TRANSITIONS[s] | _ANY_ACTIVE_EXIT
for s in TERMINAL:
    TRANSITIONS[s] = {'RECEIVED'}       # a new command starts a new task
# the user answered a question (e.g. which table): re-verify from the object onwards
# (M13) "go back to the start": COMPLETED after the final localized position is verified
TRANSITIONS['NAVIGATING'] = TRANSITIONS['NAVIGATING'] | {'COMPLETED'}
TRANSITIONS['INTERPRETING'] = TRANSITIONS['INTERPRETING'] | {'VERIFYING_DESTINATION'}   # go_to: no object
TRANSITIONS['WAITING_FOR_USER'] = {'RECEIVED', 'VERIFYING_OBJECT',
                                  'TASK_INVALID',     # "no" to "Search the room?" -> not present
                                  'CANCELLED'}        # cancel / "stop" while a question is open


class IllegalTransition(RuntimeError):
    pass


class TaskStateMachine:
    def __init__(self):
        self.state = 'IDLE'
        self.history = [('IDLE', '')]
        self.verified = False

    def transition(self, new, message=''):
        if new not in STATES:
            raise IllegalTransition(f'unknown state {new}')
        if new not in TRANSITIONS.get(self.state, set()):
            raise IllegalTransition(f'{self.state} -> {new} not allowed')
        if new in MOTION_STATES and not self.verified:
            raise IllegalTransition(f'{new} requires TASK_VALID first')
        if new == 'TASK_VALID':
            self.verified = True
        if new == 'RECEIVED':
            self.verified = False
        self.state = new
        self.history.append((new, message))
        return new

    @property
    def motion_allowed(self):
        return self.verified and self.state in MOTION_STATES | {'TASK_VALID'}

    @property
    def terminal(self):
        return self.state in TERMINAL or self.state == 'IDLE'
