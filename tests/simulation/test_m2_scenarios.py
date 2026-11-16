#!/usr/bin/env python3
"""M2 simulation tests 1-4 against the running bringup (real sensors, real LLM).

Prerequisite (robot spawned looking at table_1):
    ros2 launch launch/bringup.launch.py x:=3.0 y:=-1.4 yaw:=-1.5708
Run:
    python3 tests/simulation/test_m2_scenarios.py

Test-side actions (not part of the system): a survey rotation via /cmd_vel BEFORE tasks so the
camera sees the placement area, and `gz service .../remove` to simulate a user removing an object
or the placement area. Ground truth (`gz model -p`) is used only for checking results.
Commands go through the website backend (http://127.0.0.1:8000).
"""
import json
import os
import math
import re
import subprocess
import sys
import time

import rclpy
import requests
from geometry_msgs.msg import Twist
from mm_interfaces.msg import DetectedObjectArray, DetectedSurfaceArray, Notification, TaskState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState

API = 'http://127.0.0.1:8000'
ROBOT = 'industrial_mobile_manipulator'
MSG_OBJ = ('The red bottle is not present in the environment. '
           'Please check the environment and try again.')
MSG_DEST = ('The requested destination is not present in the environment. '
            'Please check the environment and try again.')
TERMINAL = {'TASK_VALID', 'TASK_INVALID', 'WAITING_FOR_USER', 'FAILED', 'CANCELLED', 'COMPLETED'}
ARM = ['arm_shoulder_joint', 'arm_upper_joint', 'arm_forearm_joint', 'arm_wrist_joint',
       'gripper_left_finger_joint', 'gripper_right_finger_joint']


def gz_pose(model, tries=3):
    """Ground-truth pose via `gz model -p`. Retried: under load the query can return nothing
    (likely cause of the M7 T3b crash: motion_delta indexed None -> TypeError)."""
    for _ in range(tries):
        out = subprocess.run(['gz', 'model', '-m', model, '-p'], capture_output=True, text=True,
                             timeout=20).stdout
        if 'Pose' in out:
            break
        time.sleep(1.0)
    else:
        return None
    nums = re.findall(r'\[([-\d.e ]+)\]', out.split('Pose')[1])
    return [float(v) for v in nums[0].split()] + [float(v) for v in nums[1].split()]


def gz_remove(model):
    out = subprocess.run(['gz', 'service', '-s', '/world/lab/remove', '--reqtype', 'gz.msgs.Entity',
                          '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req',
                          f'name: "{model}" type: MODEL'], capture_output=True, text=True,
                         timeout=20).stdout
    return 'true' in out


class Probe(Node):
    def __init__(self):
        # sim time: dwell()/timeouts must match the system's sim-time thresholds (RTF < 1)
        super().__init__('m2_scenario_probe',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        latched = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.objects, self.surfaces, self.joints = [], [], {}
        self.states, self.notes, self.cmd_vel_msgs = [], [], 0
        self.odom = None
        self.create_subscription(DetectedObjectArray, '/perception/objects',
                                 lambda m: setattr(self, 'objects', list(m.objects)), 10)
        self.create_subscription(DetectedSurfaceArray, '/perception/surfaces',
                                 lambda m: setattr(self, 'surfaces', list(m.surfaces)), 10)
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self.joints.update(zip(m.name, m.position)), 10)
        self.create_subscription(TaskState, '/task/state', lambda m: self.states.append(m), latched)
        self.create_subscription(Notification, '/task/notification',
                                 lambda m: self.notes.append(m), latched)
        self.create_subscription(Twist, '/cmd_vel', self._cmd, 10)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.self_publishing = False

    def _cmd(self, _):
        if not self.self_publishing:
            self.cmd_vel_msgs += 1

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def yaw(self):
        q = self.odom.pose.pose.orientation
        return 2 * math.atan2(q.z, q.w)

    def rotate_by(self, angle, wz=0.4):
        """Test-side survey rotation (closed loop on odom yaw)."""
        self.self_publishing = True
        start = self.yaw()
        t = Twist()
        while True:
            self.spin_for(0.05)
            done = math.atan2(math.sin(self.yaw() - start), math.cos(self.yaw() - start))
            if abs(done) >= abs(angle) - 0.02:
                break
            t.angular.z = math.copysign(wz if abs(angle) - abs(done) > 0.3 else 0.15, angle)
            self.cmd_pub.publish(t)
        self.cmd_pub.publish(Twist())
        self.spin_for(1.0)
        self.self_publishing = False

    def dwell(self, sim_sec):
        end = self.sim_now() + sim_sec
        while self.sim_now() < end:
            self.spin_for(0.1)

    def run_command(self, text, timeout=180):
        n0 = len(self.states)
        r = requests.post(f'{API}/api/command', json={'text': text}, timeout=15).json()
        if not r.get('accepted'):
            return r, None, [], []
        tid, end = r['task_id'], time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin_for(0.2)
            mine = [s for s in self.states[n0:] if s.task_id == tid]
            if mine and mine[-1].state in TERMINAL:
                self.spin_for(1.0)
                status = requests.get(f'{API}/api/status', timeout=5).json()
                notes = [n for n in self.notes if n.task_id == tid]
                return r, status, [s.state for s in mine], notes
        return r, None, [s.state for s in self.states[n0:] if s.task_id == tid], []


def track(probe, color, otype):
    return [o for o in probe.objects if o.color == color and o.object_type == otype]


def run_t3b_only(p, record, results):
    """T3b alone: 'purple tray' is never an observable destination -> TASK_INVALID with the exact
    destination message, shown + spoken on the website, and no robot/arm motion."""
    page = PageWatcher()
    try:
        record('website page connected', page.connected, f'connected={page.connected}')
        text = 'Pick up the blue bottle and place it on the purple tray'
        before = snapshot(p)
        if before[0] is None:
            raise RuntimeError('ground truth (gz model -p) returned nothing before the command')
        cmd_before = p.cmd_vel_msgs
        n_spoken = page.js('window.__spoken.length')
        _, status, seq, notes = p.run_command(text)
        p.dwell(2.0)
        after = snapshot(p)
        if after[0] is None:
            raise RuntimeError('ground truth (gz model -p) returned nothing after the command')
        st = (status or {}).get('state') or {}
        note = next((n for n in notes if n.code == 'DESTINATION_NOT_FOUND'), None)
        web_ok = any(n['text'] == MSG_DEST for n in (status or {}).get('notifications') or [])
        dpos, dyaw, dj = motion_delta(before, after)
        record('T3b unknown destination -> rejected with destination message, no motion',
               st.get('state') == 'TASK_INVALID' and note is not None and note.text == MSG_DEST
               and note.speak and web_ok and 'VERIFYING_DESTINATION' in seq
               and dpos < 0.002 and dyaw < 0.002 and dj < 0.01 and p.cmd_vel_msgs == cmd_before,
               f'states {seq}; notification="{note.text if note else None}" speak='
               f'{note.speak if note else None}; on /api/status={web_ok}; moved {dpos * 1000:.1f} mm '
               f'/ {dyaw:.4f} rad, joints {dj:.4f} rad, /cmd_vel {p.cmd_vel_msgs - cmd_before}')
        time.sleep(2.0)
        banner = page.js("document.getElementById('banner').textContent")
        toasts = page.js("[...document.querySelectorAll('.toast')].map(t => t.textContent)")
        spoken = page.js('window.__spoken')[n_spoken:]
        ind = page.js("(() => { const a = document.querySelector('#indicators li.active');"
                      " return a ? a.dataset.name : ''; })()")
        record('T3b on the website: message shown (banner + toast + indicator) and spoken',
               banner == MSG_DEST and MSG_DEST in toasts and MSG_DEST in spoken
               and ind == 'Destination not found',
               f'banner {banner!r}; toast present={MSG_DEST in toasts}; spoken {spoken}; '
               f'indicator {ind!r}')
    finally:
        page.close()
        p.destroy_node()
        rclpy.shutdown()
    n_ok = sum(ok for _, ok, _ in results)
    print(f'\n{n_ok}/{len(results)} passed')
    return 0 if n_ok == len(results) else 1


def snapshot(probe):
    return gz_pose(ROBOT), {j: probe.joints.get(j) for j in ARM}


def motion_delta(before, after):
    (p0, j0), (p1, j1) = before, after
    if p0 is None or p1 is None:
        raise RuntimeError('ground truth unavailable: `gz model -p` returned nothing after retries')
    dpos = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    dyaw = abs(math.atan2(math.sin(p1[5] - p0[5]), math.cos(p1[5] - p0[5])))
    djoint = max(abs(j1[j] - j0[j]) for j in ARM)
    return dpos, dyaw, djoint


class PageWatcher:
    """Headless Chrome on the website (M5 harness, speech recorder), in its own thread/event loop,
    so the test can read what the PAGE shows and speaks for a command sent by this test."""

    def __init__(self):
        import asyncio
        import subprocess
        import tempfile
        import threading
        import urllib.request
        import websockets
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from test_m5_website import CHROME, SPEECH_RECORDER, Page
        self.loop = asyncio.new_event_loop()
        threading.Thread(target=self.loop.run_forever, daemon=True).start()
        self.chrome = subprocess.Popen([CHROME, '--headless', '--no-sandbox', '--remote-debugging-port=9336',
                                        f'--user-data-dir={tempfile.mkdtemp(prefix="chrome_")}', 'about:blank'],
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

        async def setup():
            for _ in range(50):
                try:
                    targets = json.load(urllib.request.urlopen('http://127.0.0.1:9336/json'))
                    break
                except OSError:
                    await asyncio.sleep(0.2)
            url = next(t for t in targets if t['type'] == 'page')['webSocketDebuggerUrl']
            self.ws = await websockets.connect(url, max_size=None)
            self.pg = Page(self.ws)
            await self.pg.cmd('Page.enable')
            await self.pg.cmd('Page.addScriptToEvaluateOnNewDocument', source=SPEECH_RECORDER)
            await self.pg.cmd('Page.navigate', url=API)
            return await self.pg.wait("document.getElementById('conn').textContent === 'Connected'", 30)
        self.connected = asyncio.run_coroutine_threadsafe(setup(), self.loop).result(60)

    def js(self, expr):
        import asyncio
        return asyncio.run_coroutine_threadsafe(self.pg.js(expr), self.loop).result(30)

    def close(self):
        self.chrome.terminate()


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('--only', default='', help="'T3b': only the unknown-destination case")
    only = ap.parse_args().only
    rclpy.init()
    p = Probe()
    results = []

    def record(name, ok, detail):
        results.append((name, ok, detail))
        print(f'{"PASS" if ok else "FAIL"}  {name}: {detail}', flush=True)

    # ---- readiness
    t0 = time.monotonic()
    while time.monotonic() - t0 < 120:
        p.spin_for(0.5)
        try:
            health = requests.get(f'{API}/api/health', timeout=2).json()
        except requests.RequestException:
            continue
        if p.objects and p.odom and abs(p.joints.get('arm_forearm_joint', 0) - 0.35) < 0.05 \
                and 'perception' in health:
            break
    else:
        print('system not ready (perception / arm observe pose / backend)')
        return 1
    print(f'ready after {time.monotonic() - t0:.0f} s', flush=True)
    if only == 'T3b':
        return run_t3b_only(p, record, results)

    # ---- survey (test setup): look at the placement area, then back at table_1
    p.rotate_by(2.0)
    p.dwell(4.0)
    pa = [s for s in p.surfaces if s.surface_type == 'placement_area']
    p.rotate_by(-2.0)
    p.dwell(3.0)
    gt_pa = gz_pose('placement_area')
    if pa:
        e = math.hypot(pa[0].center.x - gt_pa[0], pa[0].center.y - gt_pa[1])
        record('setup: placement area observed', e < 0.15 and pa[0].n_observations >= 3,
               f'{pa[0].id} at ({pa[0].center.x:.3f}, {pa[0].center.y:.3f}, {pa[0].center.z:.3f}) '
               f'GT ({gt_pa[0]:.3f}, {gt_pa[1]:.3f}, 0.400) err {e:.3f} m, '
               f'n={pa[0].n_observations}, free r={pa[0].free_spot_radius:.2f} m')
    else:
        record('setup: placement area observed', False, 'not detected')

    # ---- Test 1: red bottle present -> detected and localized
    gt = {c: gz_pose(f'{c}_bottle') for c in ('red', 'blue', 'green')}
    for c in ('red', 'blue', 'green'):
        tr = track(p, c, 'bottle')
        if len(tr) != 1:
            record(f'T1 {c} bottle detected and localized', False, f'{len(tr)} tracks')
            continue
        o = tr[0]
        g = gt[c]
        e = math.dist([o.position.x, o.position.y, o.position.z], [g[0], g[1], g[2] + 0.125])
        record(f'T1 {c} bottle detected and localized', e < 0.03 and o.n_observations >= 5,
               f'{o.id} ({o.position.x:.3f}, {o.position.y:.3f}, {o.position.z:.3f}) GT centre '
               f'({g[0]:.3f}, {g[1]:.3f}, {g[2] + 0.125:.3f}) err {e * 1000:.1f} mm, '
               f'n={o.n_observations}, type_conf={o.type_confidence:.2f}, '
               f'conf={o.confidence:.2f}, size h={o.size.z:.3f} m')

    # ---- Test 4: red, blue, green present -> only red selected
    before = snapshot(p)
    cmd_before = p.cmd_vel_msgs
    _, status, seq, notes = p.run_command('Pick up the red bottle and put it in the placement area')
    after = snapshot(p)
    st = (status or {}).get('state') or {}
    red = track(p, 'red', 'bottle')
    sel_ok = bool(red) and st.get('object_id') == red[0].id
    ver = (st.get('verification') or {}).get('object') or {}
    record('T4 only the red bottle is selected',
           st.get('state') == 'TASK_VALID' and sel_ok and 'blue' not in st.get('object_id', '')
           and 'green' not in st.get('object_id', ''),
           f'states {seq}; object_id={st.get("object_id")} (red track {red[0].id if red else None}); '
           f'destination_id={st.get("destination_id")}; message="{st.get("message")}"; '
           f'candidates={ver.get("candidates")}')
    dpos, dyaw, dj = motion_delta(before, after)
    record('T4 no motion during verification (M2 has no execution)',
           dpos < 0.002 and dyaw < 0.002 and dj < 0.01 and p.cmd_vel_msgs == cmd_before,
           f'robot moved {dpos * 1000:.1f} mm / {dyaw:.4f} rad, max joint change {dj:.4f} rad, '
           f'/cmd_vel msgs {p.cmd_vel_msgs - cmd_before}')

    # ---- similar objects: "the bottle" with three bottles -> ask, do not pick one
    _, status, seq, notes = p.run_command('Pick up the bottle and put it in the placement area')
    st = (status or {}).get('state') or {}
    record('extra: ambiguous "the bottle" -> WAITING_FOR_USER, no object chosen',
           st.get('state') == 'WAITING_FOR_USER' and not st.get('object_id'),
           f'states {seq}; message="{st.get("message")}"')

    # ---- Test 2: red bottle absent, blue present -> no motion, exact message
    removed = gz_remove('red_bottle')
    p.dwell(5.0)                                    # absence timeout 3 s (sim) + margin
    red_left = track(p, 'red', 'bottle')
    blue_left = track(p, 'blue', 'bottle')
    record('T2 setup: red bottle removed, perception dropped its track, blue still tracked',
           removed and not red_left and len(blue_left) == 1,
           f'gz remove ok={removed}; red tracks={len(red_left)}; blue tracks={len(blue_left)}')
    before = snapshot(p)
    cmd_before = p.cmd_vel_msgs
    r0, status, seq, notes = p.run_command('Pick up the red bottle and put it in the placement area')
    st = (status or {}).get('state') or {}
    q = ((st.get('verification') or {}).get('object') or {})
    record('T2 red absent -> asks "Search the room?" first (M11), nothing chosen',
           st.get('state') == 'WAITING_FOR_USER' and q.get('question') == "I can't see the red bottle. "
           'Search the room?' and [c['id'] for c in q.get('choices') or []] == ['search:yes', 'search:no']
           and not st.get('object_id'),
           f'states {seq}; question={q.get("question")!r}; choices={[c["id"] for c in q.get("choices") or []]}')
    # answer "No" through the website API -> the exact mandatory message, no search, no motion
    n0 = len(p.notes)
    ans = requests.post(f'{API}/api/choose', json={'task_id': r0.get('task_id'), 'choice_id': 'search:no',
                                                   'source': 'test'}, timeout=15).json()
    end = time.monotonic() + 30
    while time.monotonic() < end and not any(n.code == 'OBJECT_NOT_FOUND' for n in p.notes[n0:]):
        p.spin_for(0.2)
    p.dwell(2.0)
    status = requests.get(f'{API}/api/status', timeout=5).json()
    notes = [n for n in p.notes if n.task_id == r0.get('task_id')]
    seq = seq + [s.state for s in p.states if s.task_id == r0.get('task_id')][-1:]
    after = snapshot(p)
    st = (status or {}).get('state') or {}
    web_notes = (status or {}).get('notifications') or []
    note = next((n for n in notes if n.code == 'OBJECT_NOT_FOUND'), None)
    web_ok = any(n['text'] == MSG_OBJ and n['code'] == 'OBJECT_NOT_FOUND' for n in web_notes)
    record('T2 answer "No" -> TASK_INVALID with exact message (ROS + website API, speak flag)',
           st.get('state') == 'TASK_INVALID' and note is not None and note.text == MSG_OBJ
           and note.speak and web_ok and not st.get('object_id'),
           f'states {seq}; notification="{note.text if note else None}" speak='
           f'{note.speak if note else None}; on /api/status={web_ok}')
    dpos, dyaw, dj = motion_delta(before, after)
    record('T2 robot and arm stay stationary',
           dpos < 0.002 and dyaw < 0.002 and dj < 0.01 and p.cmd_vel_msgs == cmd_before,
           f'robot moved {dpos * 1000:.1f} mm / {dyaw:.4f} rad, max joint change {dj:.4f} rad, '
           f'/cmd_vel msgs {p.cmd_vel_msgs - cmd_before}')

    # ---- Test 3: destination absent
    p.rotate_by(2.0)
    p.dwell(2.0)
    removed = gz_remove('placement_area')
    p.dwell(6.0)                                    # surface absence timeout 4 s + margin
    pa_left = [s for s in p.surfaces if s.surface_type == 'placement_area']
    p.rotate_by(-2.0)
    p.dwell(3.0)
    record('T3 setup: placement area removed and its track dropped', removed and not pa_left,
           f'gz remove ok={removed}; placement_area tracks={len(pa_left)}')
    for label, text in [('T3a placement area removed',
                         'Pick up the blue bottle and put it in the placement area'),
                        ('T3b unknown destination',
                         'Pick up the blue bottle and place it on the purple tray'),
                        ('T3c shelf (no shelves in the M11 world)',
                         'Pick up the blue bottle and put it on the shelf')]:
        before = snapshot(p)
        cmd_before = p.cmd_vel_msgs
        _, status, seq, notes = p.run_command(text)
        p.dwell(2.0)
        after = snapshot(p)
        st = (status or {}).get('state') or {}
        note = next((n for n in notes if n.code == 'DESTINATION_NOT_FOUND'), None)
        web_ok = any(n['text'] == MSG_DEST for n in (status or {}).get('notifications') or [])
        dpos, dyaw, dj = motion_delta(before, after)
        record(f'{label} -> rejected with destination message, no motion',
               st.get('state') == 'TASK_INVALID' and note is not None and note.text == MSG_DEST
               and note.speak and web_ok and 'VERIFYING_DESTINATION' in seq
               and dpos < 0.002 and dyaw < 0.002 and dj < 0.01 and p.cmd_vel_msgs == cmd_before,
               f'states {seq}; notification="{note.text if note else None}"; on /api/status='
               f'{web_ok}; moved {dpos * 1000:.1f} mm, joints {dj:.4f} rad, '
               f'/cmd_vel {p.cmd_vel_msgs - cmd_before}')

    p.destroy_node()
    rclpy.shutdown()
    n_ok = sum(ok for _, ok, _ in results)
    print(f'\n{n_ok}/{len(results)} passed')
    with open('logs/m2_scenarios.json', 'w') as fh:
        json.dump([{'name': n, 'pass': ok, 'detail': d} for n, ok, d in results], fh, indent=1)
    return 0 if n_ok == len(results) else 1


if __name__ == '__main__':
    sys.exit(main())
