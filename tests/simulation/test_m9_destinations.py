#!/usr/bin/env python3
"""M9: which-destination references, clarification buttons, free place spot - THROUGH THE WEBSITE.

Prerequisite: ./start_major_project.sh (robot at the layout start). Nothing is moved in Gazebo by
this test; Gazebo ground truth (gz-transport) is used only for checking.
Steps (--steps): purple bare other e2e placement
"""
import argparse
import asyncio
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request

import websockets
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

sys.path.insert(0, os.path.dirname(__file__))
from test_m5_website import CHROME, SPEECH_RECORDER, Page  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
URL = 'http://127.0.0.1:8000'
MSG_DEST = ('The requested destination is not present in the environment. '
            'Please check the environment and try again.')
TABLE2 = (3.6, 2.4, 1.2, 0.6)            # layout table_2 (checking only)
PLACEMENT = (5.2, -0.4, 0.6, 0.8)
TERMINAL = "['COMPLETED','FAILED','TASK_INVALID','WAITING_FOR_USER','CANCELLED']"
NAMES = ('industrial_mobile_manipulator', 'red_bottle', 'blue_bottle', 'green_bottle', 'red_box',
         'blue_box', 'green_box')


class GT:
    def __init__(self):
        self.lock, self.p = threading.Lock(), {}
        self.node = GzNode()
        self.node.subscribe(Pose_V, '/world/lab/dynamic_pose/info', self.cb)

    def cb(self, m):
        with self.lock:
            for x in m.pose:
                if x.name in NAMES:
                    q = x.orientation
                    self.p[x.name] = (x.position.x, x.position.y, x.position.z,
                                      math.degrees(math.acos(max(-1, min(1, 1 - 2 * (q.x * q.x + q.y * q.y))))))

    def get(self, n):
        with self.lock:
            return self.p.get(n)


def api(path):
    with urllib.request.urlopen(URL + path, timeout=30) as r:
        return json.load(r)


async def state(pg):
    return await pg.js("document.getElementById('state-label').textContent")


async def run(steps, gt, record):
    tmp = tempfile.mkdtemp(prefix='chrome_')
    chrome = subprocess.Popen([CHROME, '--headless', '--no-sandbox', '--remote-debugging-port=9337',
                               f'--user-data-dir={tmp}', '--window-size=1280,1700', 'about:blank'],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        for _ in range(50):
            try:
                targets = json.load(urllib.request.urlopen('http://127.0.0.1:9337/json'))
                break
            except OSError:
                await asyncio.sleep(0.2)
        url = next(t for t in targets if t['type'] == 'page')['webSocketDebuggerUrl']
        async with websockets.connect(url, max_size=None) as ws:
            pg = Page(ws)
            await pg.cmd('Page.enable')
            await pg.cmd('Page.addScriptToEvaluateOnNewDocument', source=SPEECH_RECORDER)
            await pg.cmd('Page.navigate', url=URL)
            await pg.wait("document.getElementById('conn').textContent === 'Connected'", 30)

            async def survey():
                await pg.js("document.getElementById('survey-btn').click(); true")
                await asyncio.sleep(2)
                return await pg.wait("(() => { const m = document.getElementById('survey-msg').textContent;"
                                     " return !document.getElementById('survey-btn').disabled && m; })()",
                                     900, poll=2.0)

            async def command(text, until=TERMINAL, timeout=600):
                await pg.send_command(text)
                return await pg.wait(f"{until}.includes(document.getElementById('state-label').textContent)"
                                     " && document.getElementById('state-label').textContent", timeout, poll=1.0)

            async def cancel_when_navigating():
                nav = await pg.wait("['NAVIGATING','APPROACHING'].includes(document.getElementById("
                                    "'state-label').textContent)", 300)
                await asyncio.sleep(3)
                await pg.js("document.getElementById('cancel-btn').click(); true")
                st = await pg.wait("['CANCELLED','FAILED','COMPLETED'].includes(document.getElementById("
                                   "'state-label').textContent) && document.getElementById('state-label').textContent", 120)
                return bool(nav), st

            msg = await survey()
            record('setup: survey', msg and 'survey done' in msg, f'{msg!r}')

            if 'purple' in steps:
                r0 = gt.get('industrial_mobile_manipulator')
                n_sp = await pg.js('window.__spoken.length')
                st = await command('Pick up the blue bottle and place it on the purple tray')
                await asyncio.sleep(2)
                r1 = gt.get('industrial_mobile_manipulator')
                spoken = (await pg.js('window.__spoken'))[n_sp:]
                banner = await pg.js("document.getElementById('banner').textContent")
                ind = await pg.active_indicator()
                moved = math.hypot(r1[0] - r0[0], r1[1] - r0[1])
                record('missing destination ("purple tray"): exact message shown + spoken, no motion',
                       st == 'TASK_INVALID' and banner == MSG_DEST and MSG_DEST in spoken
                       and ind.startswith('Destination not found') and moved < 0.005,
                       f'state {st}; banner {banner!r}; spoken {spoken}; indicator {ind!r}; robot moved '
                       f'{moved * 1000:.1f} mm')

            if 'bare' in steps:
                r0 = gt.get('industrial_mobile_manipulator')
                st = await command('Pick up the red bottle and put it on the table')
                await asyncio.sleep(2)
                buttons = await pg.js("[...document.querySelectorAll('#choices button')].map(b => "
                                      "[b.dataset.choice, b.textContent])")
                banner = await pg.js("document.getElementById('banner').textContent")
                r1 = gt.get('industrial_mobile_manipulator')
                moved = math.hypot(r1[0] - r0[0], r1[1] - r0[1])
                record('bare "the table" with two tables -> asks which one with buttons, no motion',
                       st == 'WAITING_FOR_USER' and len(buttons) == 2
                       and [b[1].split(' (')[0] for b in buttons] == ['table 1', 'table 2']
                       and moved < 0.005,
                       f'state {st}; banner {banner!r}; buttons {buttons}; robot moved {moved * 1000:.1f} mm')
                t2 = next((b[0] for b in buttons if b[1].startswith('table 2')), None)
                task_before = await pg.js("document.getElementById('task-id').textContent")
                await pg.js(f"document.querySelector('#choices button[data-choice=\"{t2}\"]').click(); true")
                ok = await pg.wait("['TASK_VALID','NAVIGATING','APPROACHING'].includes(document.getElementById("
                                   "'state-label').textContent)", 180)
                stat = api('/api/status')
                s = stat.get('state') or {}
                logs = await pg.js("[...document.querySelectorAll('#log li span')].map(x => x.textContent)")
                chosen_log = next((x for x in logs if 'chosen by you' in x), None)
                same_task = await pg.js("document.getElementById('task-id').textContent") == task_before
                surf = {x['id']: x for x in api('/api/perception')['surfaces']}
                dest = surf.get(s.get('destination_id'), {})
                nav, cst = await cancel_when_navigating()
                record('click "table 2" -> same task resumes with table 2 (logged), then cancel',
                       bool(ok) and s.get('destination_id') == t2 and dest.get('center', [0, 0])[1] > 1.0
                       and chosen_log and same_task and cst == 'CANCELLED',
                       f'resumed to {s.get("state")}; destination {s.get("destination_id")} at '
                       f'{dest.get("center")}; log {chosen_log!r}; same task id={same_task}; '
                       f'navigating={nav}, then {cst}')

            if 'other' in steps:
                st = await command('Pick up the red bottle and put it on the other table',
                                   until="['TASK_VALID','NAVIGATING','TASK_INVALID','WAITING_FOR_USER','FAILED']")
                s = (api('/api/status').get('state') or {})
                dmsg = ((s.get('verification') or {}).get('destination') or {}).get('message', '')
                surf = {x['id']: x for x in api('/api/perception')['surfaces']}
                dest = surf.get(s.get('destination_id'), {})
                nav, cst = await cancel_when_navigating() if st in ('TASK_VALID', 'NAVIGATING') else (False, st)
                record('"the other table" -> the table the bottle is not on (table 2), logged',
                       st in ('TASK_VALID', 'NAVIGATING') and dest.get('center', [0, 0])[1] > 1.0
                       and 'other table' in dmsg and cst == 'CANCELLED',
                       f'state {st}; destination {s.get("destination_id")} at {dest.get("center")}; '
                       f'verifier message {dmsg!r}; then {cst}')

            if 'e2e' in steps:
                msg = await survey()
                n_sp = await pg.js('window.__spoken.length')
                t0 = time.monotonic()
                st = await command('Pick up the red bottle and put it on table 2', timeout=3000)
                await asyncio.sleep(3)
                b = gt.get('red_bottle')
                cx, cy, sx, sy = TABLE2
                on_t2 = abs(b[0] - cx) <= sx / 2 and abs(b[1] - cy) <= sy / 2 and abs(b[2] - 0.40) < 0.02
                gaps = {n: round(math.hypot(b[0] - gt.get(n)[0], b[1] - gt.get(n)[1]), 3)
                        for n in ('red_box', 'blue_box', 'green_box')}
                s = (api('/api/status').get('state') or {})
                fin = (s.get('verification') or {}).get('final') or {}
                spoken = (await pg.js('window.__spoken'))[n_sp:]
                record('e2e "on table 2": bottle upright on table_2, clear of the other objects (GT)',
                       st == 'COMPLETED' and on_t2 and b[3] < 10 and min(gaps.values()) > 0.07
                       and any(x.startswith('Task completed') for x in spoken),
                       f'survey {msg!r}; state {st} after {time.monotonic() - t0:.0f} s; GT bottle '
                       f'({b[0]:.3f}, {b[1]:.3f}, {b[2]:.3f}) tilt {b[3]:.1f} deg, on table_2={on_t2}; '
                       f'centre distance to neighbours {gaps}; final check {fin}; spoken {spoken[-1:]}; '
                       f'destination {s.get("destination_id")}; GT robot {gt.get("industrial_mobile_manipulator")}')

            if 'placement' in steps:
                msg = await survey()
                t0 = time.monotonic()
                st = await command('Pick up the blue bottle and put it in the placement area', timeout=3000)
                await asyncio.sleep(3)
                b = gt.get('blue_bottle')
                cx, cy, sx, sy = PLACEMENT
                on = abs(b[0] - cx) <= sx / 2 and abs(b[1] - cy) <= sy / 2 and abs(b[2] - 0.40) < 0.02
                record('regression: placement-area task still completes',
                       st == 'COMPLETED' and on and b[3] < 10,
                       f'survey {msg!r}; state {st} after {time.monotonic() - t0:.0f} s; GT blue bottle '
                       f'({b[0]:.3f}, {b[1]:.3f}, {b[2]:.3f}) tilt {b[3]:.1f} deg, on placement area={on}')
    finally:
        chrome.terminate()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--steps', nargs='*', default=['purple', 'bare', 'other', 'e2e', 'placement'])
    args = ap.parse_args()
    gt = GT()
    results = []

    def record(name, ok, detail):
        results.append({'name': name, 'pass': bool(ok), 'detail': detail})
        print(f'{"PASS" if ok else "FAIL"}  {name}: {detail}', flush=True)
    t0 = time.monotonic()
    while gt.get('industrial_mobile_manipulator') is None and time.monotonic() - t0 < 30:
        time.sleep(0.5)
    try:
        asyncio.run(run(set(args.steps), gt, record))
    finally:
        try:
            gt.node.unsubscribe('/world/lab/dynamic_pose/info')
        except Exception:
            pass
        print(f'\n{sum(r["pass"] for r in results)}/{len(results)} passed', flush=True)
        with open(os.path.join(ROOT, 'logs', 'm9_destinations.json'), 'w') as fh:
            json.dump(results, fh, indent=1)
    return 0 if results and all(r['pass'] for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())
