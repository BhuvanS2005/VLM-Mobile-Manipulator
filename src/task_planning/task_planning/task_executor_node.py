"""Task executor: the ONLY node that requests robot motion (navigation / manipulation actions).

RECEIVED -> INTERPRETING -> VERIFYING_OBJECT -> VERIFYING_DESTINATION -> TASK_VALID
  -> NAVIGATING (approach object) -> APPROACHING (align arm plane + re-verify the SAME object with
     fresh observations) -> MANIPULATING (pick, max 2 retries) -> NAVIGATING (approach destination)
  -> PLACING (place + perception-verified placement) -> COMPLETED
Any failure -> FAILED (robot stopped, reason reported); cancellation -> CANCELLED.
COMPLETED is only reached after the placement was verified twice: by the grasp server and then by an
INDEPENDENT final check here (fresh perception after release: same colour + type, on the destination
surface, upright height, at the reported position, and not an object that was already there).

Safety supervisor (every 0.2 s while a motion action runs): localization LOST, stale sensor data
(scan, joint states, perception), or a lost action server -> cancel the action, command zero velocity,
FAILED with code SAFETY_STOP.
Parameter execute:=false stops at TASK_VALID (M2 behaviour, used by the M2 tests).

  /task/submit   mm_interfaces/SubmitCommand   start a task from text
  /task/cancel   std_srvs/Trigger              cancel the active task
  /task/state    mm_interfaces/TaskState       every transition (transient local)
  /task/notification mm_interfaces/Notification  messages to show + speak
"""
import json
import math
import threading
import time
import uuid

import rclpy
from mm_interfaces.msg import Notification, TaskState
from mm_interfaces.action import ApproachTarget, Pick, Place
from language_understanding.schema import merge_clarification, postprocess
from mm_interfaces.srv import (ChooseOption, ParseCommand, SubmitCommand, SurveyViewpoint,
                               VerifyTask)
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from mm_interfaces.msg import DetectedObjectArray, DetectedSurfaceArray, LocalizationStatus
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from std_srvs.srv import Trigger

from task_planning.state_machine import IllegalTransition, TaskStateMachine

PROGRESS = {'RECEIVED': 0.05, 'INTERPRETING': 0.1, 'VERIFYING_OBJECT': 0.2,
            'VERIFYING_DESTINATION': 0.3, 'TASK_VALID': 0.35, 'NAVIGATING': 0.45,
            'APPROACHING': 0.55, 'MANIPULATING': 0.65, 'PLACING': 0.9}
CODES = {'NOT_FOUND': 'NOT_FOUND', 'AMBIGUOUS': 'AMBIGUOUS', 'UNCERTAIN': 'UNCERTAIN',
         'STALE': 'STALE', 'UNSUITABLE': 'UNSUITABLE',
         'PERCEPTION_UNAVAILABLE': 'PERCEPTION_UNAVAILABLE'}


class SafetyStop(Exception):
    pass


class Cancelled(Exception):
    pass


class TaskExecutor(Node):
    def __init__(self):
        super().__init__('task_executor')
        self.service_timeout = self.declare_parameter('service_timeout_s', 120.0).value
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_state = self.create_publisher(TaskState, '/task/state', latched)
        self.pub_note = self.create_publisher(Notification, '/task/notification', latched)
        clients = ReentrantCallbackGroup()
        self.parse_cli = self.create_client(ParseCommand, '/language/parse_command',
                                            callback_group=clients)
        self.execute = self.declare_parameter('execute', True).value
        self.reverify_dist = self.declare_parameter('reverify_max_shift', 0.10).value
        self.approach_ac = ActionClient(self, ApproachTarget, '/navigation/approach',
                                        callback_group=clients)
        self.pick_ac = ActionClient(self, Pick, '/manipulation/pick', callback_group=clients)
        self.place_ac = ActionClient(self, Place, '/manipulation/place', callback_group=clients)
        # ---- safety supervisor inputs (receive times in sim seconds)
        self.sensor_timeout = self.declare_parameter('safety_sensor_timeout_s', 2.0).value
        self.final_timeout = self.declare_parameter('final_verify_timeout_s', 15.0).value
        self.rx = {}
        self.loc = None
        self.objects, self.surfaces = {}, {}
        sens = ReentrantCallbackGroup()
        for topic, typ, qos in [('/scan_filtered', LaserScan, qos_profile_sensor_data),
                                ('/joint_states', JointState, 10)]:
            self.create_subscription(typ, topic, lambda _m, t=topic: self._seen(t), qos,
                                     callback_group=sens)
        self.create_subscription(DetectedObjectArray, '/perception/objects', self._on_objects, 10,
                                 callback_group=sens)
        self.create_subscription(DetectedSurfaceArray, '/perception/surfaces',
                                 lambda m: setattr(self, 'surfaces', {x.id: x for x in m.surfaces}),
                                 10, callback_group=sens)
        self.create_subscription(LocalizationStatus, '/localization/status', self._on_loc, 10,
                                 callback_group=sens)
        self.stop_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.search_cli = self.create_client(SurveyViewpoint, '/navigation/search_viewpoint',
                                             callback_group=clients)
        self.cancel_survey_cli = self.create_client(Trigger, '/navigation/cancel_survey',
                                                    callback_group=clients)
        # object types the camera can detect: only these are worth searching the room for
        self.searchable_types = list(self.declare_parameter(
            'searchable_types', ['bottle', 'box', 'cylinder']).value)
        self.searching = False
        self.clarifying = None   # last language question: the next short reply can complete it
        # object types the arm can actually grasp (level side grasp; boxes 0.10 m tall are below
        # the arm's workspace at the standoff - M13 run 082546); others are refused before motion
        self.graspable_types = list(self.declare_parameter('graspable_types', ['bottle']).value)
        # "go back to the start": the configured start pose (robot_start in the world layout,
        # passed by start_major_project.sh) - a map location, like the survey viewpoints
        hp = list(self.declare_parameter('home_pose', [0.0, 0.0, 0.0]).value)
        self.home = hp if len(hp) == 3 and self.declare_parameter('home_configured', False).value else None
        self.home_tol = self.declare_parameter('home_tolerance_m', 0.25).value
        self.verify_cli = self.create_client(VerifyTask, '/verification/verify_task',
                                             callback_group=clients)
        services = MutuallyExclusiveCallbackGroup()
        self.create_service(SubmitCommand, '/task/submit', self.on_submit, callback_group=services)
        self.create_service(Trigger, '/task/cancel', self.on_cancel, callback_group=services)
        self.create_service(ChooseOption, '/task/choose', self.on_choose, callback_group=services)
        self.pending = None      # a WAITING_FOR_USER question that can be answered with /task/choose
        self.sm = TaskStateMachine()
        self.lock = threading.Lock()
        self.task = {'task_id': '', 'text': '', 'task_json': '', 'object_id': '',
                     'destination_id': '', 'verification_json': '', 'message': ''}
        self.cancel_event = threading.Event()
        self._last_details = None
        self.worker = None
        self._publish_state('Waiting for command')
        self.get_logger().info(f'task_executor ready (execute={self.execute})')

    # -------------------------------------------------------------- publishing
    def _publish_state(self, message=''):
        t = self.task
        m = TaskState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.task_id, m.state, m.command_text = t['task_id'], self.sm.state, t['text']
        m.task_json, m.message = t['task_json'], message
        m.object_id, m.destination_id = t['object_id'], t['destination_id']
        m.verification_json = t['verification_json']
        m.progress = float(PROGRESS.get(self.sm.state, 0.0 if self.sm.state == 'IDLE' else 1.0))
        self.pub_state.publish(m)

    def _notify(self, level, code, text, speak=True):
        n = Notification()
        n.header.stamp = self.get_clock().now().to_msg()
        n.task_id, n.level, n.code, n.text, n.speak = self.task['task_id'], level, code, text, speak
        self.pub_note.publish(n)
        self.get_logger().info(f'[{level}] {code}: {text}')

    def _go(self, state, message=''):
        if self.cancel_event.is_set() and state != 'CANCELLED':
            raise Cancelled()
        with self.lock:
            self.sm.transition(state, message)
            self.task['message'] = message
            self._publish_state(message)

    # -------------------------------------------------------------- services
    def on_submit(self, req, res):
        text = (req.text or '').strip()
        with self.lock:
            busy = self.worker is not None and self.worker.is_alive()
        if busy:
            res.accepted, res.message = False, f'Busy with task in state {self.sm.state}.'
            return res
        if not text:
            res.accepted, res.message = False, 'Empty command.'
            return res
        self.pending = None      # a new command replaces any open question
        task_id = uuid.uuid4().hex[:8]
        self.task = {'task_id': task_id, 'text': text, 'task_json': '', 'object_id': '',
                     'destination_id': '', 'verification_json': '', 'message': ''}
        self.cancel_event.clear()
        self.worker = threading.Thread(target=self._run, args=(text,), daemon=True)
        self.worker.start()
        res.accepted, res.task_id, res.message = True, task_id, 'Task received.'
        return res

    def on_choose(self, req, res):
        """The user picked one of the offered destinations: resume the SAME task (same task id),
        re-verifying the object and the chosen destination with fresh perception."""
        with self.lock:
            busy = self.worker is not None and self.worker.is_alive()
            p = self.pending
        if busy or p is None or self.sm.state != 'WAITING_FOR_USER' or \
                req.task_id != p['task_id']:
            res.accepted, res.message = False, 'There is no open question for this task.'
            return res
        choice = next((c for c in p['choices'] if c['id'] == req.choice_id), None)
        if (choice is None and p.get('kind') != 'search'
                and req.choice_id in ('ref:other', 'ref:left', 'ref:right')):
            # "the other one" / "left" / "right": resolved by the verifier from perception,
            # exactly like the same words in a typed command (never guessed here)
            task = json.loads(p['task_json'])
            dest = task['destination']
            dest['attributes'] = [a for a in dest.get('attributes', [])
                                  if not a.startswith(('ref:', 'id:'))] + [req.choice_id]
            self.pending = None
            self.cancel_event.clear()
            self.get_logger().info(f'task {req.task_id}: answer {req.choice_id} -> re-verify')
            self.worker = threading.Thread(target=self._run, args=(p['text'], json.dumps(task)),
                                           daemon=True)
            self.worker.start()
            res.accepted, res.message = True, f'Answer "{req.choice_id[4:]}" accepted; re-verifying.'
            return res
        if choice is None:
            res.accepted, res.message = False, f'"{req.choice_id}" is not one of the offered choices.'
            return res
        if p.get('kind') == 'search':
            self.pending = None
            self.cancel_event.clear()
            if choice['id'] == 'search:no':
                # exact mandatory message; nothing moved and nothing is substituted
                self.get_logger().info(f'task {req.task_id}: user declined the search')
                self._go('TASK_INVALID', p['message'])
                self._notify('error', 'OBJECT_NOT_FOUND', p['message'])
                res.accepted, res.message = True, 'Search declined. ' + p['message']
                return res
            self.get_logger().info(f'task {req.task_id}: user asked to search the room')
            self._notify('info', 'SEARCH_ACCEPTED', 'Searching the room.', speak=False)
            self.worker = threading.Thread(target=self._run, args=(p['text'], p['task_json'], True),
                                           daemon=True)
            self.worker.start()
            res.accepted, res.message = True, 'Searching the room.'
            return res
        task = json.loads(p['task_json'])
        dest = task['destination']
        dest['attributes'] = [a for a in dest.get('attributes', [])
                              if not a.startswith(('ref:', 'id:'))] + [f'id:{choice["id"]}']
        self.pending = None
        self.cancel_event.clear()
        msg = f'Using {choice["label"]} at ({choice["x"]:.2f}, {choice["y"]:.2f}), chosen by you.'
        self.get_logger().info(f'task {req.task_id}: user chose {choice["id"]} ({choice["label"]})')
        self._notify('info', 'DESTINATION_CHOSEN', msg, speak=False)
        self.worker = threading.Thread(target=self._run, args=(p['text'], json.dumps(task)),
                                       daemon=True)
        self.worker.start()
        res.accepted, res.message = True, msg
        return res

    def on_cancel(self, req, res):
        with self.lock:
            active = self.worker is not None and self.worker.is_alive()
            pending = self.pending
        if not active and pending is not None and self.sm.state == 'WAITING_FOR_USER':
            self.pending = None                      # cancel / "stop" while a question is open
            self._go('CANCELLED', 'Task cancelled by the user')
            self._notify('warning', 'CANCELLED', 'The task was cancelled.')
            res.success, res.message = True, 'Cancelled the open question.'
            return res
        if not active:
            res.success, res.message = False, 'No active task.'
            return res
        self.cancel_event.set()
        if self.searching and self.cancel_survey_cli.service_is_ready():
            self.cancel_survey_cli.call_async(Trigger.Request())   # stops the robot mid-viewpoint
        res.success, res.message = True, 'Cancelling.'
        return res

    # -------------------------------------------------------------- task flow
    def _call(self, client, req, timeout=None):
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'service {client.srv_name} not available')
        fut = client.call_async(req)
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        waited = 0.0
        while not done.wait(0.2):
            waited += 0.2
            if self.cancel_event.is_set():
                raise Cancelled()
            if waited > (timeout or self.service_timeout):
                raise RuntimeError(f'service {client.srv_name} timed out')
        return fut.result()

    def _run(self, text, resume_json=None, search=False):
        try:
            if resume_json is not None:          # answer to a question: skip parsing
                task_json = resume_json
            else:
                self._go('RECEIVED', f'Command received: "{text}"')
                self._go('INTERPRETING', 'Interpreting the command')
                parsed = self._call(self.parse_cli, ParseCommand.Request(text=text))
                task_json = parsed.task_json
                prev, self.clarifying = self.clarifying, None
                if not parsed.ok and parsed.status != 'error' and prev is not None:
                    # an answer to the robot's question: fill only the missing parts (deterministic),
                    # then the merged task goes through the same checks as a typed command
                    merged = merge_clarification(json.loads(prev['task_json']), text)
                    if merged is not None:
                        combined = f'{prev["text"]}. {text}'
                        mt, issues = postprocess(merged, combined)
                        self.get_logger().info(f'clarification "{text}" merged into "{prev["text"]}" '
                                               f'-> {mt["status"]} {json.dumps(mt)}')
                        task_json = json.dumps(mt)
                        parsed.ok = mt['status'] == 'ok'
                        parsed.status, parsed.clarification = mt['status'], mt['clarification'] or ''
                        parsed.task_json, text = task_json, combined
            if resume_json is None and not parsed.ok:
                if parsed.status == 'ambiguous' and parsed.task_json:
                    self.clarifying = {'text': text, 'task_json': parsed.task_json}
                if parsed.status == 'error':
                    self._go('FAILED', parsed.clarification)
                    self._notify('error', 'LANGUAGE_ERROR', parsed.clarification)
                elif parsed.status == 'ambiguous':
                    self._go('WAITING_FOR_USER', parsed.clarification)
                    self._notify('warning', 'CLARIFICATION_NEEDED', parsed.clarification)
                else:
                    self._go('TASK_INVALID', parsed.clarification)
                    self._notify('error', 'INVALID_COMMAND', parsed.clarification)
                return
            self.task['task_json'] = task_json
            task = json.loads(task_json)
            if task.get('action') == 'go_to':
                self._go_home()
                return

            details = {}
            self._go('VERIFYING_OBJECT', 'Verifying object')
            if search:
                self._search_room(task_json)
            r = self._call(self.verify_cli, VerifyTask.Request(task_json=task_json,
                                                               scope='object'))
            details['object'] = json.loads(r.details_json or '{}').get('object')
            self._last_details = r.details_json
            self.task['verification_json'] = json.dumps(details)
            tgt = task.get('target_object') or {}
            if (not r.valid and r.object_status == 'NOT_FOUND' and not search
                    and tgt.get('type') in self.searchable_types):
                # not in the list: ask before ANY motion; the robot and arm stay still
                name = ' '.join(x for x in (tgt.get('color'), tgt.get('type')) if x)
                q = f"I can't see the {name}. Search the room?"
                choices = [{'id': 'search:yes', 'label': 'Search the room', 'x': 0.0, 'y': 0.0},
                           {'id': 'search:no', 'label': 'No', 'x': 0.0, 'y': 0.0}]
                details['object'] = dict(details['object'] or {}, question=q, choices=choices)
                self.task['verification_json'] = json.dumps(details)
                self.pending = {'task_id': self.task['task_id'], 'text': text, 'kind': 'search',
                                'task_json': task_json, 'choices': choices, 'message': r.message}
                self._go('WAITING_FOR_USER', q)
                self._notify('warning', 'SEARCH_QUESTION', q)
                self.get_logger().info(f'task {self.task["task_id"]}: {q}')
                return
            if not self._finish_if_failed(r, r.object_status, 'OBJECT'):
                return
            want = (task.get('target_object') or {}).get('type')
            if task.get('required_manipulation', 'none') != 'none' and want not in self.graspable_types:
                name = ' '.join(x for x in ((task.get('target_object') or {}).get('color'), want) if x)
                kinds = ', '.join(f'{t}s' for t in self.graspable_types)
                msg = (f'I can see the {name}, but I can only grasp {kinds} at the moment. '
                       f'The robot did not move.')
                self._go('TASK_INVALID', msg)
                self._notify('error', 'NOT_GRASPABLE', msg)
                return
            self.task['object_id'] = r.object_id
            if task.get('destination'):
                self._go('VERIFYING_DESTINATION', 'Verifying destination')
                r = self._call(self.verify_cli, VerifyTask.Request(task_json=task_json,
                                                                   scope='destination'))
                details['destination'] = json.loads(r.details_json or '{}').get('destination')
                self.task['verification_json'] = json.dumps(details)
                choices = (details['destination'] or {}).get('choices') or []
                if not r.valid and r.needs_user and choices:
                    # ask which one (website buttons); never pick one silently
                    self.pending = {'task_id': self.task['task_id'], 'text': text,
                                    'task_json': task_json, 'choices': choices}
                    self._go('WAITING_FOR_USER', r.message)
                    self._notify('warning', 'DESTINATION_CHOICE', r.message)
                    self.get_logger().info(f'task {self.task["task_id"]}: asking which destination '
                                           f'({[c["label"] for c in choices]})')
                    return
                if not self._finish_if_failed(r, r.destination_status, 'DESTINATION'):
                    return
                self.get_logger().info(f'task {self.task["task_id"]}: destination '
                                       f'{r.destination_id}: {r.message}')
                self.task['destination_id'] = r.destination_id
            msg = 'Task verified. ' + ' '.join(
                d['message'] for d in details.values() if d and d.get('message'))
            self._go('TASK_VALID', msg)
            self._notify('success', 'TASK_VALID', msg)
            if self.execute:
                self._execute_task(task, details)
        except SafetyStop as e:
            self.get_logger().error(f'safety stop: {e}')
            try:
                self._go('FAILED', f'Safety stop: {e}')
            except IllegalTransition:
                pass
            self._notify('error', 'SAFETY_STOP', f'Safety stop: {e}. The robot stopped.')
        except Cancelled:
            self._go('CANCELLED', 'Task cancelled by the user')
            self._notify('warning', 'CANCELLED', 'The task was cancelled.')
        except (RuntimeError, IllegalTransition) as e:
            self.get_logger().error(f'task failed: {e}')
            try:
                self._go('FAILED', str(e))
            except IllegalTransition:
                pass
            self._notify('error', 'FAILED', f'The task failed: {e}')

    # -------------------------------------------------------------- execution
    # -------------------------------------------------------------- safety supervisor
    def _sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _seen(self, topic):
        self.rx[topic] = self._sim_now()

    def _on_objects(self, m):
        self.objects = {o.id: o for o in m.objects}
        self._seen('/perception/objects')

    def _on_loc(self, m):
        self.loc = m
        self._seen('/localization/status')

    def _safety_violation(self, client):
        now = self._sim_now()
        for topic in ('/scan_filtered', '/joint_states', '/perception/objects',
                      '/localization/status'):
            t = self.rx.get(topic)
            if t is None or now - t > self.sensor_timeout:
                age = 'never received' if t is None else f'{now - t:.1f} s old'
                return f'sensor data missing or stale: {topic} ({age})'
        if self.loc is not None and self.loc.state == 'LOST':
            return f'localization lost ({self.loc.reason})'
        if client is not None and not client.server_is_ready():
            return f'subsystem disconnected: {client._action_name}'
        return ''

    def _action(self, client, goal, what, timeout=1200.0, feedback=None):
        """Run an action goal; cancel it if the task is cancelled. Returns the result."""
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(f'{what}: action server not available')
        h = self._wait_future(client.send_goal_async(goal, feedback_callback=feedback), 15.0)
        if h is None or not h.accepted:
            raise RuntimeError(f'{what}: goal rejected')
        fut = h.get_result_async()
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        waited = 0.0
        while not done.wait(0.2):
            waited += 0.2
            if self.cancel_event.is_set():
                self._wait_future(h.cancel_goal_async(), 10.0)
                done.wait(30.0)
                self.stop_pub.publish(Twist())
                raise Cancelled()
            why = self._safety_violation(client)
            if why:
                self._wait_future(h.cancel_goal_async(), 10.0)
                for _ in range(5):
                    self.stop_pub.publish(Twist())
                done.wait(30.0)
                raise SafetyStop(f'{what}: {why}')
            if waited > timeout:
                self._wait_future(h.cancel_goal_async(), 10.0)
                raise RuntimeError(f'{what}: timed out')
        return fut.result().result

    @staticmethod
    def _wait_future(fut, timeout):
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        return fut.result() if done.wait(timeout) else None

    def _fail(self, code, text):
        self._go('FAILED', text)
        self._notify('error', code, text)

    def _final_verification(self, task, dest_id, placed, before_ids, t_release):
        """Independent check of identity + position before COMPLETED (never trusts the placer)."""
        color = task['target_object'].get('color')
        otype = task['target_object'].get('type')
        s = self.surfaces.get(dest_id)
        if s is None:
            return None, 'destination no longer perceived'
        end = time.monotonic() + self.final_timeout
        why = 'no fresh observation of the object on the destination'
        while time.monotonic() < end:
            for o in list(self.objects.values()):
                if o.color != color or o.object_type != otype:
                    continue
                fresh = (o.last_seen.sec + o.last_seen.nanosec * 1e-9) > t_release
                on = (abs(o.position.x - s.center.x) <= s.size.x / 2 and
                      abs(o.position.y - s.center.y) <= s.size.y / 2)
                upright = abs(o.position.z - s.center.z - o.size.z / 2) < 0.04
                near = math.hypot(o.position.x - placed.x, o.position.y - placed.y) < 0.06
                new = o.id not in before_ids
                if fresh and on and upright and near and new:
                    return o, ''
                if fresh and on:
                    why = (f'{o.id}: upright={upright}, at reported position={near}, '
                           f'new on the destination={new}')
            time.sleep(0.5)
        return None, why

    def _go_home(self):
        """Navigation-only task: verify (start pose configured; localization and a safe path are
        checked by the approach action before any motion), drive with Nav2 (collision checking,
        localization watch, safety supervisor), then verify the final localized position."""
        self._go('VERIFYING_DESTINATION', 'Checking the start position')
        if self.home is None:
            msg = 'The start position is not configured, so I cannot go there.'
            self._go('TASK_INVALID', msg)
            self._notify('error', 'DESTINATION_NOT_FOUND', msg)
            return
        x, y, yaw = self.home
        dest = {'status': 'FOUND', 'message': f'Start position ({x:.2f}, {y:.2f})', 'id': 'home',
                'reasons': [], 'candidates': ['home'], 'choices': [], 'state': 'TASK_VALID'}
        self.task['verification_json'] = json.dumps({'destination': dest})
        self.task['destination_id'] = 'home'
        msg = f'Task verified. Going back to the start position ({x:.2f}, {y:.2f}).'
        self._go('TASK_VALID', msg)
        self._notify('success', 'TASK_VALID', msg)
        if not self.execute:
            return
        self._go('NAVIGATING', 'Going back to the start position')
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        r = self._action(self.approach_ac, ApproachTarget.Goal(target_kind='pose', pose=p), 'navigation')
        if not r.success:
            return self._fail('NAVIGATION_FAILED', f'Navigation failed: {r.message}')
        fp = r.final_pose.pose.position
        err = math.hypot(fp.x - x, fp.y - y)
        if err > self.home_tol:
            return self._fail('NAVIGATION_FAILED', f'The robot stopped {err:.2f} m from the start '
                                                   f'position; not reporting arrival.')
        self.get_logger().info(f'task {self.task["task_id"]}: at the start position (error {err:.2f} m)')
        self._go('COMPLETED', f'Back at the start position ({fp.x:.2f}, {fp.y:.2f}).')
        self._notify('success', 'TASK_COMPLETED', f'Task completed. I am back at the start position, '
                                                  f'verified at ({fp.x:.2f}, {fp.y:.2f}).')

    def _execute_task(self, task, details):
        for client, name in ((self.approach_ac, 'navigation'), (self.pick_ac, 'manipulation'),
                             (self.place_ac, 'placement')):
            if not client.wait_for_server(timeout_sec=5.0):
                return self._fail('FAILED', f'The {name} subsystem is not available; the robot '
                                            f'did not move.')
        why = self._safety_violation(None)
        if why:
            return self._fail('SAFETY_STOP', f'Not starting: {why}. The robot did not move.')
        obj_id, dest_id = self.task['object_id'], self.task['destination_id']
        obj_phrase = ' '.join(p for p in (task['target_object'].get('color'),
                                          task['target_object'].get('type')) if p)
        verified = (details.get('object') or {})
        v_pos = next((o for o in json.loads(self._last_details or '{}').get('objects', [])
                      if o['id'] == obj_id), None)

        # ---- navigate to the object
        self._go('NAVIGATING', f'Navigating to the {obj_phrase}')
        r = self._action(self.approach_ac, ApproachTarget.Goal(target_kind='object',
                                                               target_id=obj_id), 'navigation')
        if not r.success:
            return self._fail('NAVIGATION_FAILED', f'Navigation failed: {r.message}')
        # ---- align the arm plane and re-verify the same object with fresh observations
        self._go('APPROACHING', f'Approaching the {obj_phrase}')
        r = self._action(self.approach_ac, ApproachTarget.Goal(target_kind='align',
                                                               target_id=obj_id), 'alignment')
        if not r.success:
            return self._fail('NAVIGATION_FAILED', f'Alignment failed: {r.message}')
        rv = self._call(self.verify_cli, VerifyTask.Request(task_json=self.task['task_json'],
                                                            scope='object_fresh'))   # never memory
        if not rv.valid or rv.object_id != obj_id:
            text = (f'The {obj_phrase} could not be re-confirmed before grasping '
                    f'({rv.object_status}: {rv.message}). The robot stopped.')
            return self._fail('OBJECT_NOT_CONFIRMED', text)
        now_obj = next((o for o in json.loads(rv.details_json).get('objects', [])
                        if o['id'] == obj_id), None)
        if v_pos and now_obj and math.hypot(now_obj['x'] - v_pos['x'],
                                            now_obj['y'] - v_pos['y']) > self.reverify_dist:
            return self._fail('OBJECT_NOT_CONFIRMED', f'The {obj_phrase} moved since verification; '
                                                      f'the robot stopped.')
        # ---- grasp
        self._go('MANIPULATING', f'Grasping the {obj_phrase}')
        r = self._action(self.pick_ac, Pick.Goal(object_id=obj_id, max_retries=-1), 'pick')
        if not r.success:
            return self._fail('MANIPULATION_FAILED', f'Manipulation failed after {r.attempts} '
                                                     f'attempt(s): {r.message}')
        self._notify('info', 'GRASPED', f'The {obj_phrase} is grasped.', speak=False)
        # ---- transport to the destination
        self._go('NAVIGATING', 'Navigating to the destination')
        r = self._action(self.approach_ac, ApproachTarget.Goal(target_kind='surface',
                                                               target_id=dest_id), 'navigation')
        if not r.success:
            return self._fail('NAVIGATION_FAILED', f'Navigation to the destination failed: '
                                                   f'{r.message} (the object is still held)')
        # ---- place + verify
        self._go('PLACING', f'Placing the {obj_phrase}')
        color = task['target_object'].get('color')
        otype = task['target_object'].get('type')
        sd = self.surfaces.get(dest_id)
        before = {o.id for o in self.objects.values() if sd is not None and o.color == color and
                  o.object_type == otype and abs(o.position.x - sd.center.x) <= sd.size.x / 2 and
                  abs(o.position.y - sd.center.y) <= sd.size.y / 2}
        release = {}

        def place_fb(m):
            if m.feedback.phase == 'RELEASING' and 't' not in release:
                release['t'] = self._sim_now()
        r = self._action(self.place_ac, Place.Goal(surface_id=dest_id,
                                                   object_color=task['target_object'].get('color') or '',
                                                   object_type=task['target_object'].get('type') or ''),
                         'place', feedback=place_fb)
        if not r.success:
            return self._fail('MANIPULATION_FAILED', f'Placing failed: {r.message}')
        if 't' not in release:
            return self._fail('VERIFICATION_FAILED', 'The release time is unknown, so the placement '
                                                     'cannot be verified. Success is NOT reported.')
        t_release = release['t'] + 1.0       # only observations after the gripper opened
        o, why = self._final_verification(task, dest_id, r.placed_position, before, t_release)
        if o is None:
            return self._fail('VERIFICATION_FAILED', f'The {obj_phrase} was released, but its final '
                                                     f'position could not be verified ({why}). '
                                                     f'Success is NOT reported.')
        self.task['verification_json'] = json.dumps({**json.loads(
            self.task['verification_json'] or '{}'), 'final': {
            'object_id': o.id, 'color': o.color, 'type': o.object_type,
            'x': o.position.x, 'y': o.position.y, 'z': o.position.z, 'destination': dest_id}})
        msg = (f'Task completed. The {obj_phrase} is on the destination, verified at '
               f'({o.position.x:.2f}, {o.position.y:.2f}).')
        self._go('COMPLETED', msg)
        self._notify('success', 'TASK_COMPLETED', msg)

    def _search_room(self, task_json):
        """User said yes: visit the search viewpoints (nearest first) and stop as soon as the
        object is verified. Cancel stops the robot (cancel_survey). Raises Cancelled."""
        self.searching = True
        try:
            i, count = 0, 1
            while i < count:
                if self.cancel_event.is_set():
                    raise Cancelled()
                self._go('VERIFYING_OBJECT', f'Searching the room: viewpoint {i + 1}')
                r = self._call(self.search_cli, SurveyViewpoint.Request(index=i), timeout=900.0)
                count = max(count, r.count)
                self.get_logger().info(f'search viewpoint {i + 1}/{r.count}: {r.message}')
                self._notify('info', 'SEARCHING', f'Search viewpoint {i + 1} of {r.count}: '
                                                  f'{"done" if r.success else r.message}', speak=False)
                if self.cancel_event.is_set():
                    raise Cancelled()
                if not r.success and 'localization' in r.message:
                    raise SafetyStop(f'search stopped: {r.message}')
                v = self._call(self.verify_cli, VerifyTask.Request(task_json=task_json, scope='object'))
                if v.valid:
                    self.get_logger().info(f'search: object verified after viewpoint {i + 1}')
                    return
                i += 1
        finally:
            self.searching = False

    def _finish_if_failed(self, r, status, what):
        """Return True if verification passed; otherwise move to the terminal state + notify."""
        if r.valid:
            return True
        state = 'WAITING_FOR_USER' if r.needs_user else (
            'FAILED' if status == 'PERCEPTION_UNAVAILABLE' else 'TASK_INVALID')
        self._go(state, r.message)
        code = f'{what}_{CODES.get(status, status)}'
        self._notify('warning' if r.needs_user else 'error', code, r.message)
        return False


def main():
    rclpy.init()
    node = TaskExecutor()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
