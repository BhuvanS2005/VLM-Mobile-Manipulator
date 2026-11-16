#!/usr/bin/env python3
"""M5 tests 9 and 10 THROUGH THE REAL WEBSITE (headless Chrome driven over the DevTools protocol).

Prerequisite: ./start_major_project.sh (robot at the layout start, website on :8000).
Run:   python3 tests/simulation/test_m5_website.py [--steps missing e2e cancel]

The page is used like a user would: type into the command box, click Send / Survey / Cancel, and read
what the page shows (indicators, banner, verification card, log, toasts). Speech: headless Chrome has
no audio output, so a recorder is installed in front of window.speechSynthesis.speak; the test checks
that the page handed the exact notification text to the browser speech API (audio itself is not
verifiable headless). Gazebo ground truth (gz-transport) is used only to check the robot / bottle.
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

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
URL = 'http://127.0.0.1:8000'
CHROME = os.path.expanduser('~/.cache/ms-playwright/chromium_headless_shell-1208/'
                            'chrome-headless-shell-linux64/chrome-headless-shell')
PLACEMENT = (5.2, -0.4, 0.6, 0.8)
SPEECH_RECORDER = """
window.__spoken = [];
(function () {
  const rec = (u) => window.__spoken.push(typeof u === 'string' ? u : u.text);
  if (!('SpeechSynthesisUtterance' in window)) {
    window.SpeechSynthesisUtterance = function (t) { this.text = t; };
  }
  if ('speechSynthesis' in window) {
    const orig = window.speechSynthesis.speak.bind(window.speechSynthesis);
    window.speechSynthesis.speak = (u) => { rec(u); try { orig(u); } catch (e) {} };
  } else {
    window.speechSynthesis = { speak: rec, resume() {}, cancel() {} };
  }
})();
"""


class GroundTruth:
    def __init__(self):
        self.lock = threading.Lock()
        self.p = {}
        self.node = GzNode()
        self.node.subscribe(Pose_V, '/world/lab/dynamic_pose/info', self.cb)

    def cb(self, m):
        with self.lock:
            for x in m.pose:
                if x.name in ('industrial_mobile_manipulator', 'red_bottle', 'blue_bottle'):
                    q = x.orientation
                    self.p[x.name] = (x.position.x, x.position.y, x.position.z,
                                      math.atan2(2 * (q.w * q.z + q.x * q.y),
                                                 1 - 2 * (q.y * q.y + q.z * q.z)),
                                      math.acos(max(-1, min(1, 1 - 2 * (q.x * q.x + q.y * q.y)))))

    def get(self, name):
        with self.lock:
            return self.p.get(name)

    def close(self):
        try:
            self.node.unsubscribe('/world/lab/dynamic_pose/info')
        except Exception:
            pass


class Page:
    """Minimal Chrome DevTools Protocol client."""

    def __init__(self, ws):
        self.ws, self.n = ws, 0

    async def cmd(self, method, **params):
        self.n += 1
        mid = self.n
        await self.ws.send(json.dumps({'id': mid, 'method': method, 'params': params}))
        while True:
            m = json.loads(await self.ws.recv())
            if m.get('id') == mid:
                if 'error' in m:
                    raise RuntimeError(m['error'])
                return m.get('result', {})

    async def js(self, expr):
        r = await self.cmd('Runtime.evaluate', expression=expr, returnByValue=True,
                           awaitPromise=True)
        if 'exceptionDetails' in r:
            raise RuntimeError(r['exceptionDetails'])
        return r['result'].get('value')

    async def wait(self, expr, timeout, poll=0.5, on_poll=None):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                v = await self.js(expr)
            except RuntimeError:          # page not loaded yet
                v = None
            if on_poll:
                await on_poll()
            if v:
                return v
            await asyncio.sleep(poll)
        return None

    async def active_indicator(self):
        return await self.js("(() => { const a = document.querySelector('#indicators li.active');"
                             " return a ? a.dataset.name + '|' + a.className : ''; })()")

    async def send_command(self, text):
        """Send a command and wait until the page shows the NEW task id (never act on the
        previous task's state). Returns the new task label."""
        prev = await self.js("document.getElementById('task-id').textContent")
        await self.js(f"document.getElementById('cmd-input').value = {json.dumps(text)};"
                      "document.getElementById('send-btn').click(); true")
        new = await self.wait(f"(() => {{ const t = document.getElementById('task-id').textContent;"
                              f" return t && t !== {json.dumps(prev)} && t; }})()", 60)
        return new


async def run(steps, gt, record):
    tmp = tempfile.mkdtemp(prefix='chrome_')
    chrome = subprocess.Popen([CHROME, '--headless', '--no-sandbox', '--remote-debugging-port=9334',
                               f'--user-data-dir={tmp}', '--window-size=1280,1600', 'about:blank'],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        for _ in range(50):
            try:
                targets = json.load(urllib.request.urlopen('http://127.0.0.1:9334/json'))
                break
            except OSError:
                await asyncio.sleep(0.2)
        target = next(t for t in targets if t['type'] == 'page')
        async with websockets.connect(target['webSocketDebuggerUrl'], max_size=None) as ws:
            pg = Page(ws)
            await pg.cmd('Page.enable')
            await pg.cmd('Page.addScriptToEvaluateOnNewDocument', source=SPEECH_RECORDER)
            await pg.cmd('Page.navigate', url=URL)
            ok = await pg.wait("document.getElementById('conn').textContent === 'Connected'", 30)
            title = await pg.js('document.title')
            conn = await pg.js("document.getElementById('conn').textContent")
            n_ind = await pg.js("document.querySelectorAll('#indicators li').length")
            record('website loads and connects (WebSocket)', bool(ok) and n_ind == 15,
                   f'title={title!r}, connection={conn!r}, status indicators={n_ind}')

            if 'camera' in steps:
                await pg.js("document.getElementById('cam-btn') && document.getElementById('cam-btn').click(); true")
                cam_ok = await pg.wait("document.getElementById('cam-img').naturalWidth > 0", 40)
                record('camera panel open during the tests', bool(cam_ok), f'stream showing={bool(cam_ok)}')

            if 'missing' in steps:
                text = 'Pick up the yellow cup and put it in the placement area'
                expected = ('The yellow cup is not present in the environment. '
                            'Please check the environment and try again.')
                r0 = gt.get('industrial_mobile_manipulator')
                n_spoken = await pg.js('window.__spoken.length')
                await pg.send_command(text)
                st = await pg.wait("['TASK_INVALID','WAITING_FOR_USER','FAILED','COMPLETED']"
                                   ".includes(document.getElementById('state-label').textContent)"
                                   " && document.getElementById('state-label').textContent", 120)
                await asyncio.sleep(1.5)
                ind = await pg.active_indicator()
                banner = await pg.js("document.getElementById('banner').textContent")
                toasts = await pg.js("[...document.querySelectorAll('.toast')].map(t => t.textContent)")
                spoken = (await pg.js('window.__spoken'))[n_spoken:]
                objtxt = await pg.js("document.getElementById('obj-text').textContent")
                r1 = gt.get('industrial_mobile_manipulator')
                moved = math.hypot(r1[0] - r0[0], r1[1] - r0[1])
                record('T10a website: missing object -> error shown, spoken, robot stationary',
                       st == 'TASK_INVALID' and ind.startswith('Object not found|') and 'bad' in ind
                       and expected in toasts and expected in spoken and banner == expected
                       and moved < 0.005,
                       f'state {st}; active indicator {ind!r}; banner {banner!r}; toast present='
                       f'{expected in toasts}; spoken={spoken}; object card {objtxt!r}; robot moved '
                       f'{moved * 1000:.1f} mm')

            if 'e2e' in steps:
                await pg.js("document.getElementById('survey-btn').click(); true")
                msg = await pg.wait("(() => { const m = document.getElementById('survey-msg').textContent;"
                                    " return /survey done|failed|viewpoint|not moving|busy/.test(m) && m; })()",
                                    900, poll=2.0)
                record('T10b-1 website: Survey button -> robot surveys', msg and 'survey done' in msg,
                       f'survey message {msg!r}')
                n_spoken = await pg.js('window.__spoken.length')
                seen = []

                async def track():
                    a = await pg.active_indicator()
                    if a and (not seen or seen[-1] != a.split('|')[0]):
                        seen.append(a.split('|')[0])
                await pg.send_command('Pick up the red bottle and put it in the placement area')
                st = await pg.wait("['COMPLETED','FAILED','TASK_INVALID','WAITING_FOR_USER','CANCELLED']"
                                   ".includes(document.getElementById('state-label').textContent)"
                                   " && document.getElementById('state-label').textContent",
                                   3000, poll=1.0, on_poll=track)
                await asyncio.sleep(2.0)
                await track()
                final_card = await pg.js("document.getElementById('final-text').textContent")
                obj_card = await pg.js("document.getElementById('obj-text').textContent")
                dest_card = await pg.js("document.getElementById('dest-text').textContent")
                spoken = (await pg.js('window.__spoken'))[n_spoken:]
                logs = await pg.js("[...document.querySelectorAll('#log li span')].map(s => s.textContent)")
                progress = await pg.js("document.getElementById('progress-bar').style.width")
                cancel_disabled = await pg.js("document.getElementById('cancel-btn').disabled")
                status = json.load(urllib.request.urlopen(f'{URL}/api/status'))
                fin = ((status.get('state') or {}).get('verification') or {}).get('final') or {}
                b = gt.get('red_bottle')
                cx, cy, sx, sy = PLACEMENT
                on_area = abs(b[0] - cx) <= sx / 2 and abs(b[1] - cy) <= sy / 2
                upright = b[4] < math.radians(10) and abs(b[2] - 0.40) < 0.02
                err = math.hypot(fin.get('x', 99) - b[0], fin.get('y', 99) - b[1])
                done_spoken = [s for s in spoken if s.startswith('Task completed.')]
                record('T10b website end-to-end: command -> Task completed, shown + spoken',
                       st == 'COMPLETED' and seen and seen[-1] == 'Task completed' and done_spoken
                       and progress == '100%' and cancel_disabled and on_area and upright,
                       f'state {st}; indicators seen {seen}; object card {obj_card!r}; destination '
                       f'card {dest_card!r}; progress {progress}; spoken {spoken}; log entries {len(logs)}')
                record('T9 final verification of identity and position before success',
                       st == 'COMPLETED' and fin.get('color') == 'red' and fin.get('type') == 'bottle'
                       and err < 0.05 and on_area and upright and 'Verified red bottle' in final_card
                       and seen.index('Placing') < seen.index('Task completed'),
                       f'final card {final_card!r}; executor final check {fin}; GT bottle '
                       f'({b[0]:.3f}, {b[1]:.3f}, {b[2]:.3f}), tilt {math.degrees(b[4]):.1f} deg, '
                       f'on placement area={on_area}; verified-vs-GT error {err * 1000:.0f} mm')

            if 'cancel' in steps:
                await pg.send_command('Pick up the blue bottle and put it on the placement area')
                nav = await pg.wait("['NAVIGATING','APPROACHING'].includes("
                                    "document.getElementById('state-label').textContent)", 300)
                await asyncio.sleep(4.0)                      # let it drive for a moment
                enabled = not await pg.js("document.getElementById('cancel-btn').disabled")
                await pg.js("document.getElementById('cancel-btn').click(); true")
                st = await pg.wait("['CANCELLED','FAILED','COMPLETED'].includes("
                                   "document.getElementById('state-label').textContent)"
                                   " && document.getElementById('state-label').textContent", 120)
                await asyncio.sleep(3.0)
                a = gt.get('industrial_mobile_manipulator')
                await asyncio.sleep(4.0)
                c = gt.get('industrial_mobile_manipulator')
                still = math.hypot(c[0] - a[0], c[1] - a[1]) < 0.01
                banner = await pg.js("document.getElementById('banner').textContent")
                record('T10c website: Cancel button stops the task and the robot',
                       bool(nav) and enabled and st == 'CANCELLED' and still,
                       f'was navigating={bool(nav)}; cancel enabled={enabled}; final state {st}; '
                       f'banner {banner!r}; robot still after cancel={still}')
            shot = await pg.cmd('Page.captureScreenshot', format='png')
            import base64
            with open(os.path.join(ROOT, 'logs', 'm5_website.png'), 'wb') as fh:
                fh.write(base64.b64decode(shot['data']))
    finally:
        chrome.terminate()
        try:
            chrome.wait(timeout=5)
        except subprocess.TimeoutExpired:
            chrome.kill()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--steps', nargs='*', default=['missing', 'e2e', 'cancel'])
    ap.add_argument('--camera', action='store_true', help='keep the camera panel open (M7 load test)')
    args = ap.parse_args()
    gt = GroundTruth()
    results = []

    def record(name, ok, detail):
        results.append({'name': name, 'pass': bool(ok), 'detail': detail})
        print(f'{"PASS" if ok else "FAIL"}  {name}: {detail}', flush=True)
    t0 = time.monotonic()
    while gt.get('industrial_mobile_manipulator') is None and time.monotonic() - t0 < 30:
        time.sleep(0.5)
    try:
        asyncio.run(run(set(args.steps) | ({'camera'} if args.camera else set()), gt, record))
    finally:
        gt.close()
        print(f'\n{sum(r["pass"] for r in results)}/{len(results)} passed', flush=True)
        with open(os.path.join(ROOT, 'logs', 'm5_website.json'), 'w') as fh:
            json.dump(results, fh, indent=1)
    return 0 if results and all(r['pass'] for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())
