"""Backend bridge between the website and ROS 2 (FastAPI + WebSocket, rclpy in a thread).

Website: GET /  (static HTML/CSS/JS from share/user_interface/web)
REST:  POST /api/command {"text": ...} -> /task/submit
       POST /api/survey                -> /navigation/survey (look around to build perception memory)
       GET  /api/camera.mjpg           -> annotated perception image (MJPEG, 320x240, <= 8 fps), only
                                          subscribed to ROS while at least one viewer is connected
       GET  /api/camera/status
       POST /api/gazebo/open           -> start the Gazebo GUI (gz sim -g) unless one is already open
All of these extras are display/input only and isolated from the task pipeline.
       POST /api/cancel                -> /task/cancel
       GET  /api/status                -> latest task state + recent notifications
       GET  /api/perception            -> latest tracked objects and surfaces
       GET  /api/health                -> which ROS inputs are alive
WS:    /ws  pushes {"type": "state"|"notification"|"perception"|"navigation"|"manipulation"|
                      "safety"|"survey", "data": {...}}
"""
import asyncio
import json
import os
import subprocess
import threading
import time
from collections import deque

import rclpy
import uvicorn
from ament_index_python.packages import get_package_share_directory
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi import Request
from fastapi.responses import FileResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
from mm_interfaces.action import ApproachTarget, Pick, Place
from mm_interfaces.msg import (DetectedObjectArray, DetectedSurfaceArray, LocalizationStatus,
                               Notification, TaskState)
from nav2_msgs.msg import CollisionMonitorState
from mm_interfaces.srv import ChooseOption, SubmitCommand
from pydantic import BaseModel
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger


def _sec(t):
    return t.sec + t.nanosec * 1e-9


class Bridge(Node):
    def __init__(self):
        super().__init__('web_bridge')
        self.host = self.declare_parameter('host', '127.0.0.1').value
        self.port = self.declare_parameter('port', 8000).value
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state, self.notes = None, deque(maxlen=50)
        self.perception = {'objects': [], 'surfaces': [], 'stamp': None}
        self.rx = {}
        self.ws_clients = 0
        self.events = deque(maxlen=500)      # (seq, event) consumed by websocket clients
        self.seq = 0
        self.cond = threading.Condition()
        self.create_subscription(TaskState, '/task/state', self.on_state, latched)
        self.create_subscription(Notification, '/task/notification', self.on_note, latched)
        self.create_subscription(DetectedObjectArray, '/perception/objects', self.on_objects, 10)
        self.create_subscription(DetectedSurfaceArray, '/perception/surfaces', self.on_surfaces, 10)
        self.submit_cli = self.create_client(SubmitCommand, '/task/submit')
        self.survey_cli = self.create_client(Trigger, '/navigation/survey')
        self.choose_cli = self.create_client(ChooseOption, '/task/choose')
        self.safety = {'collision_monitor': 'no event yet', 'localization': 'UNKNOWN', 'match': None,
                       'loc_reason': ''}
        self.navigation = {}
        self.manipulation = {}
        self.survey = {'running': False, 'message': ''}
        self._last_perc_push = 0.0
        self.cam_lock = threading.Lock()
        self.cam_sub, self.cam_clients, self.cam_jpeg = None, 0, None
        self.cam_last_enc, self.cam_frames = 0.0, 0
        self.create_subscription(CollisionMonitorState, '/collision_monitor_state', self.on_cm, 10)
        self.create_subscription(LocalizationStatus, '/localization/status', self.on_loc, 10)
        self.create_subscription(ApproachTarget.Impl.FeedbackMessage,
                                 '/navigation/approach/_action/feedback', self.on_nav_fb, 10)
        self.create_subscription(Pick.Impl.FeedbackMessage,
                                 '/manipulation/pick/_action/feedback', self.on_pick_fb, 10)
        self.create_subscription(Place.Impl.FeedbackMessage,
                                 '/manipulation/place/_action/feedback', self.on_place_fb, 10)
        self.cancel_cli = self.create_client(Trigger, '/task/cancel')

    def _push(self, kind, data):
        with self.cond:
            self.seq += 1
            self.events.append((self.seq, {'type': kind, 'data': data}))
            self.cond.notify_all()

    def on_state(self, m):
        self.state = {'task_id': m.task_id, 'state': m.state, 'command': m.command_text,
                      'task': json.loads(m.task_json) if m.task_json else None,
                      'message': m.message, 'object_id': m.object_id,
                      'destination_id': m.destination_id,
                      'verification': json.loads(m.verification_json) if m.verification_json else None,
                      'progress': m.progress, 'stamp': _sec(m.header.stamp)}
        self.rx['task_state'] = time.time()
        self._push('state', self.state)

    def on_note(self, m):
        n = {'task_id': m.task_id, 'level': m.level, 'code': m.code, 'text': m.text,
             'speak': m.speak, 'stamp': _sec(m.header.stamp)}
        self.notes.append(n)
        self._push('notification', n)

    CM_ACTIONS = {0: 'clear', 1: 'stop', 2: 'slowdown', 3: 'approach', 4: 'limit'}

    def on_cm(self, m):
        state = self.CM_ACTIONS.get(m.action_type, str(m.action_type))
        state = state if m.action_type == 0 else f'{state} ({m.polygon_name})'
        if state != self.safety['collision_monitor']:
            self.safety['collision_monitor'] = state
            self._push('safety', dict(self.safety))

    def on_loc(self, m):
        changed = m.state != self.safety['localization']
        self.safety.update(localization=m.state, match=round(m.match_ratio, 2), loc_reason=m.reason)
        self.rx['localization'] = time.time()
        if changed:
            self._push('safety', dict(self.safety))

    def on_nav_fb(self, m):
        f = m.feedback
        self.navigation = {'phase': f.phase, 'distance_remaining': round(f.distance_remaining, 2),
                           'recoveries': f.recoveries, 'localization': f.localization,
                           'time': time.time()}
        self._push('navigation', self.navigation)

    def on_pick_fb(self, m):
        self.manipulation = {'action': 'pick', 'phase': m.feedback.phase,
                             'attempt': m.feedback.attempt, 'time': time.time()}
        self._push('manipulation', self.manipulation)

    def on_place_fb(self, m):
        self.manipulation = {'action': 'place', 'phase': m.feedback.phase, 'time': time.time()}
        self._push('manipulation', self.manipulation)

    # ------------------------------------------------------------ camera stream (display only)
    CAM_W, CAM_H, CAM_FPS, CAM_QUALITY = 320, 240, 8.0, 70

    def camera_attach(self):
        with self.cam_lock:
            self.cam_clients += 1
            if self.cam_sub is None:
                self.cam_sub = self.create_subscription(Image, '/perception/debug_image',
                                                        self.on_camera, qos_profile_sensor_data)

    def camera_detach(self):
        with self.cam_lock:
            self.cam_clients = max(0, self.cam_clients - 1)
            if self.cam_clients == 0 and self.cam_sub is not None:
                self.destroy_subscription(self.cam_sub)
                self.cam_sub = None

    def on_camera(self, m):
        try:
            now = time.time()
            if now - self.cam_last_enc < 1.0 / self.CAM_FPS:
                return
            import cv2
            import numpy as np
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
            small = cv2.resize(img, (self.CAM_W, self.CAM_H), interpolation=cv2.INTER_AREA)
            ok, jpg = cv2.imencode('.jpg', cv2.cvtColor(small, cv2.COLOR_RGB2BGR),
                                   [cv2.IMWRITE_JPEG_QUALITY, self.CAM_QUALITY])
            if ok:
                self.cam_jpeg, self.cam_last_enc = jpg.tobytes(), now
                self.cam_frames += 1
        except Exception as e:      # noqa: BLE001 - display path only
            self.get_logger().warn(f'camera frame skipped: {e}', throttle_duration_sec=10.0)

    # ------------------------------------------------------------ Gazebo GUI (display only)
    @staticmethod
    def gazebo_gui_pids():
        """Running Gazebo GUIs on THIS Gazebo partition (gz sim -g / gz sim gui)."""
        part = os.environ.get('GZ_PARTITION', '')
        out = []
        for d in os.listdir('/proc'):
            if not d.isdigit():
                continue
            try:
                with open(f'/proc/{d}/cmdline', 'rb') as fh:
                    cmd = fh.read().replace(b'\0', b' ').decode(errors='ignore')
                with open(f'/proc/{d}/environ', 'rb') as fh:
                    env = fh.read()
            except OSError:
                continue
            if ('gz sim -g' in cmd or 'gz sim gui' in cmd) and \
                    f'GZ_PARTITION={part}'.encode() in env:
                out.append(int(d))
        return out

    def open_gazebo(self):
        running = self.gazebo_gui_pids()
        if running:
            return {'status': 'already_open', 'pids': running,
                    'message': 'The 3D view is already open.'}
        if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
            return {'status': 'error', 'message': 'No display available to the backend (start the '
                                                  'system from a desktop terminal to use the 3D view).'}
        log = os.path.join(os.environ.get('PROJECT_ROOT', '/tmp'), 'logs', 'gazebo_gui.log')
        try:
            fh = open(log, 'w')
            proc = subprocess.Popen(['gz', 'sim', '-g'], stdout=fh, stderr=subprocess.STDOUT,
                                    stdin=subprocess.DEVNULL, start_new_session=True)
        except OSError as e:
            return {'status': 'error', 'message': f'Could not start the Gazebo GUI: {e}'}
        time.sleep(3.0)
        if proc.poll() is not None:
            return {'status': 'error', 'message': f'The Gazebo GUI exited (code {proc.returncode}); '
                                                  f'see logs/gazebo_gui.log'}
        return {'status': 'started', 'pids': [proc.pid], 'message': 'The 3D view is opening.'}

    def run_survey(self):
        self.survey = {'running': True, 'message': 'Looking around...'}
        self._push('survey', self.survey)
        try:
            r = self.call(self.survey_cli, Trigger.Request(), timeout=900.0)
            self.survey = {'running': False, 'message': r.message, 'success': r.success}
        except HTTPException as e:
            self.survey = {'running': False, 'message': str(e.detail), 'success': False}
        self._push('survey', self.survey)

    def on_objects(self, m):
        self.perception['objects'] = [{
            'id': o.id, 'type': o.object_type, 'color': o.color, 'confidence': round(o.confidence, 3),
            'position': [round(o.position.x, 3), round(o.position.y, 3), round(o.position.z, 3)],
            'n_observations': o.n_observations, 'last_seen': _sec(o.last_seen),
            'in_view': o.in_view} for o in m.objects]
        self.perception['stamp'] = _sec(m.header.stamp)
        self.rx['perception'] = time.time()
        if time.time() - self._last_perc_push > 1.0:
            self._last_perc_push = time.time()
            self._push('perception', self.perception)

    def on_surfaces(self, m):
        self.perception['surfaces'] = [{
            'id': s.id, 'type': s.surface_type,
            'center': [round(s.center.x, 3), round(s.center.y, 3), round(s.center.z, 3)],
            'free_spot_radius': round(s.free_spot_radius, 3), 'n_observations': s.n_observations,
            'last_seen': _sec(s.last_seen), 'in_view': s.in_view} for s in m.surfaces]

    def call(self, client, req, timeout=10.0):
        if not client.wait_for_service(timeout_sec=3.0):
            raise HTTPException(503, f'{client.srv_name} not available')
        fut = client.call_async(req)
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            raise HTTPException(504, f'{client.srv_name} timed out')
        return fut.result()


class Command(BaseModel):
    text: str


class Choice(BaseModel):
    task_id: str
    choice_id: str
    source: str = 'unspecified'      # button | voice (logged)


def create_app(bridge):
    app = FastAPI(title='Mobile manipulator backend')
    # resolve symlinks (colcon --symlink-install): StaticFiles refuses files that resolve elsewhere
    web = os.path.dirname(os.path.realpath(os.path.join(
        get_package_share_directory('user_interface'), 'web', 'index.html')))
    app.mount('/static', StaticFiles(directory=web), name='static')

    @app.get('/')
    def index():
        return FileResponse(os.path.join(web, 'index.html'))

    @app.get('/api/camera.mjpg')
    async def camera(request: Request):
        bridge.camera_attach()

        async def frames():
            last = None
            try:
                while not await request.is_disconnected():
                    jpg = bridge.cam_jpeg
                    if jpg is not None and jpg is not last:
                        last = jpg
                        yield (b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' +
                               str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                    await asyncio.sleep(1.0 / bridge.CAM_FPS)
            finally:
                bridge.camera_detach()
        return StreamingResponse(frames(), media_type='multipart/x-mixed-replace; boundary=frame')

    @app.get('/api/camera/status')
    def camera_status():
        return {'clients': bridge.cam_clients, 'subscribed': bridge.cam_sub is not None,
                'frames_encoded': bridge.cam_frames,
                'last_frame_age_s': round(time.time() - bridge.cam_last_enc, 2)
                if bridge.cam_last_enc else None,
                'size': [bridge.CAM_W, bridge.CAM_H], 'max_fps': bridge.CAM_FPS}

    @app.post('/api/gazebo/open')
    def gazebo_open():
        try:
            return bridge.open_gazebo()
        except Exception as e:      # noqa: BLE001 - display only
            return {'status': 'error', 'message': f'3D view failed: {e}'}

    @app.post('/api/survey')
    def survey():
        if bridge.survey.get('running'):
            return {'accepted': False, 'message': 'survey already running'}
        threading.Thread(target=bridge.run_survey, daemon=True).start()
        return {'accepted': True, 'message': 'survey started'}

    @app.post('/api/command')
    def command(cmd: Command):
        r = bridge.call(bridge.submit_cli, SubmitCommand.Request(text=cmd.text))
        return {'accepted': r.accepted, 'task_id': r.task_id, 'message': r.message}

    @app.post('/api/choose')
    def choose(c: Choice):
        """Answer a WAITING_FOR_USER question (e.g. which table) - resumes the same task."""
        bridge.get_logger().info(f'answer {c.choice_id!r} for task {c.task_id} from {c.source[:20]}')
        r = bridge.call(bridge.choose_cli, ChooseOption.Request(task_id=c.task_id,
                                                                 choice_id=c.choice_id))
        return {'accepted': r.accepted, 'message': r.message}

    @app.post('/api/cancel')
    async def cancel(request: Request):
        """Cancel the current task. Every request is logged with its source (page button, voice,
        a test script or another client), the client address/user-agent and connected clients."""
        try:
            body = await request.json()
        except Exception:      # noqa: BLE001 - empty or non-JSON body
            body = {}
        src = str((body or {}).get('source') or 'unspecified')[:40]
        ua = request.headers.get('user-agent', '?')
        client = f'{request.client.host if request.client else "?"} ' \
                 f'({"HeadlessChrome/test" if "HeadlessChrome" in ua else ua[:60]})'
        who = f'source={src}, client={client}, websocket clients connected={bridge.ws_clients}'
        bridge.get_logger().warn(f'cancel requested: {who}')
        r = await asyncio.to_thread(bridge.call, bridge.cancel_cli, Trigger.Request())
        return {'success': r.success, 'message': f'{r.message} (cancel from {src}, {client})'}

    @app.get('/api/status')
    def status():
        return {'state': bridge.state, 'notifications': list(bridge.notes)[-10:],
                'safety': bridge.safety, 'navigation': bridge.navigation,
                'manipulation': bridge.manipulation, 'survey': bridge.survey}

    @app.get('/api/perception')
    def perception():
        return bridge.perception

    @app.get('/api/health')
    def health():
        now = time.time()
        return {k: round(now - v, 1) for k, v in bridge.rx.items()}

    @app.websocket('/ws')
    async def ws(sock: WebSocket):
        await sock.accept()
        bridge.ws_clients += 1
        ua = sock.headers.get('user-agent', '?')
        bridge.get_logger().info(f'websocket client connected: {sock.client.host if sock.client else "?"} '
                                 f'({"HeadlessChrome/test" if "HeadlessChrome" in ua else ua[:60]}); '
                                 f'{bridge.ws_clients} connected')
        last = bridge.seq
        for kind, data in (('state', bridge.state), ('safety', bridge.safety),
                           ('perception', bridge.perception), ('survey', bridge.survey)):
            if data:
                await sock.send_text(json.dumps({'type': kind, 'data': data}))
        try:
            while True:
                for seq, e in list(bridge.events):
                    if seq > last:
                        await sock.send_text(json.dumps(e))
                        last = seq
                await asyncio.sleep(0.1)
        except WebSocketDisconnect:
            pass
        finally:
            bridge.ws_clients -= 1
            bridge.get_logger().info(f'websocket client disconnected; {bridge.ws_clients} connected')

    return app


def main():
    rclpy.init()
    bridge = Bridge()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(bridge)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    bridge.get_logger().info(f'web_bridge on http://{bridge.host}:{bridge.port}')
    try:
        uvicorn.run(create_app(bridge), host=bridge.host, port=bridge.port, log_level='warning')
    finally:
        # stop ROS first so the executor thread leaves spin() before Python tears down
        rclpy.try_shutdown()
        spin.join(timeout=3.0)
        ex.shutdown(timeout_sec=1.0)
        bridge.destroy_node()
