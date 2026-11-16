#!/usr/bin/env python3
"""M11 Part D: hands-free voice replies and "Search the room?" - THROUGH THE WEBSITE (headless).

Prerequisite: ./start_major_project.sh, robot at the layout start, nothing moved by hand.
Objects are moved ONLY by Gazebo command (set_pose) in the move steps; ground truth is read with
gz-transport for checking. Speech recognition is simulated (scripted answers); speech synthesis is
a recorder that reports the end of each utterance, so "listen only after speaking" is checkable.

    python3 tests/simulation/test_m11_voice_search.py --steps voice | moveA | moveB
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
from test_m5_website import CHROME, Page  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
URL = 'http://127.0.0.1:8000'
PLACEMENT = (5.2, -0.4, 0.6, 0.8)
MSG = 'The {} is not present in the environment. Please check the environment and try again.'

# scripted recognition + speech recorder (end-of-speech events), installed before the page loads
FAKES = """
window.__errors = [];
window.addEventListener('error', (e) => window.__errors.push(String(e.message)));
window.__fetches = [];
const __f = window.fetch;
window.fetch = (u, o) => { window.__fetches.push([String(u), o && o.body ? String(o.body) : '']); return __f(u, o); };
window.__spoken = [];
window.__answers = [];          // next recognition results: string | null (silence) | 'error:<code>'
window.__srStarts = [];         // [speakingAtStart, answerUsed]
const synth = { speaking: false, pending: false, paused: false,
  speak(u) { window.__spoken.push(u.text); this.speaking = true;
             setTimeout(() => { this.speaking = false; u.onend && u.onend({}); }, 400); },
  cancel() {}, resume() {}, pause() {}, getVoices() { return []; } };
Object.defineProperty(window, 'speechSynthesis', { value: synth, configurable: true });
class FakeSR {
  constructor() { this.lang = ''; }
  start() {
    const item = window.__answers.length ? window.__answers.shift() : undefined;
    window.__srStarts.push([window.speechSynthesis.speaking, item === undefined ? '(none queued)' : item]);
    setTimeout(() => this.onstart && this.onstart(), 30);
    if (item === undefined) return;                       // keeps "listening" until stopped
    setTimeout(() => {
      if (item === null) { this.onerror && this.onerror({ error: 'no-speech' }); }
      else if (String(item).startsWith('error:')) { this.onerror && this.onerror({ error: item.slice(6) }); }
      else {
        const res = Object.assign([{ transcript: item, confidence: 0.9 }], { isFinal: true });
        this.onresult && this.onresult({ resultIndex: 0, results: [res] });
      }
      setTimeout(() => this.onend && this.onend(), 30);
    }, 150);
  }
  stop() { setTimeout(() => this.onend && this.onend(), 30); }
  abort() { this.stop(); }
}
window.SpeechRecognition = FakeSR;
window.webkitSpeechRecognition = FakeSR;
"""


class GT:
    def __init__(self):
        self.lock, self.p = threading.Lock(), {}
        self.node = GzNode()
        self.node.subscribe(Pose_V, '/world/lab/dynamic_pose/info', self.cb)

    def cb(self, m):
        with self.lock:
            for x in m.pose:
                q = x.orientation
                self.p[x.name] = (x.position.x, x.position.y, x.position.z,
                                  math.degrees(math.acos(max(-1, min(1, 1 - 2 * (q.x * q.x + q.y * q.y))))))

    def get(self, n):
        with self.lock:
            return self.p.get(n)


def set_pose(name, x, y, z):
    """Test-side environment change (same as the M2/M3 tests): Gazebo set_pose service."""
    req = f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{w: 1.0}}'
    r = subprocess.run(['gz', 'service', '-s', '/world/lab/set_pose', '--reqtype', 'gz.msgs.Pose',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
                       capture_output=True, text=True, timeout=20)
    return 'true' in r.stdout


def api(path):
    with urllib.request.urlopen(URL + path, timeout=30) as r:
        return json.load(r)


def moved(gt, a):
    b = gt.get('industrial_mobile_manipulator')
    return math.hypot(b[0] - a[0], b[1] - a[1])


async def run(steps, gt, record):
    tmp = tempfile.mkdtemp(prefix='chrome_')
    chrome = subprocess.Popen([CHROME, '--headless', '--no-sandbox', '--remote-debugging-port=9338',
                               f'--user-data-dir={tmp}', '--window-size=1280,1700', 'about:blank'],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        for _ in range(50):
            try:
                targets = json.load(urllib.request.urlopen('http://127.0.0.1:9338/json'))
                break
            except OSError:
                await asyncio.sleep(0.2)
        url = next(t for t in targets if t['type'] == 'page')['webSocketDebuggerUrl']
        async with websockets.connect(url, max_size=None) as ws:
            pg = Page(ws)
            await pg.cmd('Page.enable')
            await pg.cmd('Page.addScriptToEvaluateOnNewDocument', source=FAKES)
            await pg.cmd('Page.navigate', url=URL)
            await pg.wait("document.getElementById('conn').textContent === 'Connected'", 30)
            S = "document.getElementById('state-label').textContent"

            async def state():
                return await pg.js(S)

            async def wait_state(states, timeout=300):
                return await pg.wait(f"{json.dumps(states)}.includes({S}) && {S}", timeout, poll=0.5)

            async def answers(*items):
                await pg.js(f"window.__answers.push(...{json.dumps(list(items))}); true")

            async def mic():
                await pg.js("document.getElementById('mic-btn').click(); true")

            async def survey():
                await pg.js("document.getElementById('survey-btn').click(); true")
                await asyncio.sleep(2)
                return await pg.wait("(() => { const m = document.getElementById('survey-msg').textContent;"
                                     " return !document.getElementById('survey-btn').disabled && m; })()",
                                     900, poll=2.0)

            async def voice_msg():
                return await pg.js("document.getElementById('voice-msg').textContent")

            async def fetches_since(n, path):
                return [f for f in (await pg.js('window.__fetches'))[n:] if path in f[0]]

            if 'voice' in steps:
                msg = await survey()
                record('setup: survey', msg and 'survey done' in msg, repr(msg))
                # one mic click per session (silence -> no command): unlocks hands-free re-listening
                await answers(None)
                await mic()
                await asyncio.sleep(1.5)
                r0 = gt.get('industrial_mobile_manipulator')

                # V1 valid answer "table 2" (spoken question -> auto-listen after speech), then "stop"
                await answers('table 2')
                nf, ns = await pg.js('window.__fetches.length'), await pg.js('window.__spoken.length')
                await pg.send_command('Pick up the red bottle and put it on the table')
                st = await wait_state(['NAVIGATING', 'APPROACHING', 'TASK_VALID', 'FAILED', 'TASK_INVALID'], 180)
                spoken = (await pg.js('window.__spoken'))[ns:]
                ch = await fetches_since(nf, '/api/choose')
                dest = (api('/api/status').get('state') or {}).get('destination_id')
                surf = {s['id']: s for s in api('/api/perception')['surfaces']}
                buttons_were = await pg.js("document.getElementById('choices').children.length")
                record('V1 question spoken, auto-listen after speech, "table 2" -> table 2 chosen via /api/choose',
                       st in ('NAVIGATING', 'APPROACHING', 'TASK_VALID') and any('Which one' in x for x in spoken)
                       and ch and json.loads(ch[0][1]).get('source') == 'voice'
                       and surf.get(dest, {}).get('center', [0, 0])[1] > 1.0,
                       f'state {st}; spoken {spoken}; /api/choose {ch}; destination {dest} at '
                       f'{surf.get(dest, {}).get("center")}; buttons now {buttons_were}')
                # independent of navigation (M12): "stop" right after the task resumes, before it
                # drives anywhere (the mic press during the "Task verified" speech listens when it ends)
                await answers('stop')
                nf = await pg.js('window.__fetches.length')
                await mic()
                st = await wait_state(['CANCELLED', 'FAILED', 'COMPLETED'], 120)
                cancels = await fetches_since(nf, '/api/cancel')
                await asyncio.sleep(3)
                a = gt.get('industrial_mobile_manipulator')
                await asyncio.sleep(4)
                still = moved(gt, a) < 0.01
                record('V5 "stop" right after the task resumed (whole utterance) -> cancelled, robot still',
                       st == 'CANCELLED' and cancels and 'voice' in cancels[0][1] and still,
                       f'state {st}; /api/cancel {cancels}; robot still afterwards={still}')

                # V2 unclear twice: re-ask once, then wait (buttons stay); then "cancel"
                r0 = gt.get('industrial_mobile_manipulator')
                n_starts = await pg.js('window.__srStarts.length')
                ns = await pg.js('window.__spoken.length')
                await answers('banana', 'purple elephant')
                await pg.send_command('Pick up the red bottle and put it on the table')
                await wait_state(['WAITING_FOR_USER'], 120)
                await asyncio.sleep(5)
                spoken = (await pg.js('window.__spoken'))[ns:]
                starts = (await pg.js('window.__srStarts'))[n_starts:]
                vm, st = await voice_msg(), await state()
                btns = await pg.js("document.getElementById('choices').children.length")
                record('V2 unclear answer: re-asked once, then waits with buttons; no motion',
                       st == 'WAITING_FOR_USER' and len(starts) == 2 and sum('Sorry' in x for x in spoken) == 1
                       and 'still did not understand' in vm and btns == 2 and moved(gt, r0) < 0.005,
                       f'state {st}; recognitions {starts}; spoken {spoken}; message {vm!r}; buttons {btns}; '
                       f'moved {moved(gt, r0) * 1000:.1f} mm')
                # "please stop now" is not the whole utterance: not a cancel
                nf = await pg.js('window.__fetches.length')
                await answers('please stop now')
                await mic()
                await asyncio.sleep(3)
                not_cancelled = not await fetches_since(nf, '/api/cancel') and await state() == 'WAITING_FOR_USER'
                await answers('cancel')
                await mic()
                st = await wait_state(['CANCELLED'], 60)
                record('V2b "please stop now" ignored; "cancel" (whole utterance) cancels the open question',
                       not_cancelled and st == 'CANCELLED', f'not cancelled by partial={not_cancelled}; then {st}')

                # V3 silence twice: re-ask once, then wait
                n_starts = await pg.js('window.__srStarts.length')
                ns = await pg.js('window.__spoken.length')
                await answers(None, None)
                await pg.send_command('Pick up the red bottle and put it on the table')
                await wait_state(['WAITING_FOR_USER'], 120)
                await asyncio.sleep(5)
                spoken = (await pg.js('window.__spoken'))[ns:]
                starts = (await pg.js('window.__srStarts'))[n_starts:]
                vm = await voice_msg()
                record('V3 silence: re-asked once, then waits (no third listen)',
                       len(starts) == 2 and sum('Sorry' in x for x in spoken) == 1 and 'still did not' in vm
                       and await state() == 'WAITING_FOR_USER',
                       f'recognitions {starts}; spoken {spoken}; message {vm!r}')
                await answers('stop')
                await mic()
                await wait_state(['CANCELLED'], 60)

                # V4 an answer with no question pending
                nf = await pg.js('window.__fetches.length')
                await answers('yes')
                await mic()
                await asyncio.sleep(2)
                sent = await fetches_since(nf, '/api/choose') + await fetches_since(nf, '/api/command')
                vm = await voice_msg()
                record('V4 "yes" with no question pending -> ignored, nothing sent',
                       not sent and 'No question is waiting' in vm, f'sent {sent}; message {vm!r}')

                # V6 read-back of a full voice command: "Did you say ...? Say yes to start." -> yes
                cmd = 'Pick up the red cylinder and put it in the placement area'
                nf, ns = await pg.js('window.__fetches.length'), await pg.js('window.__spoken.length')
                await answers(cmd, 'no')                 # command, then "no" to the read-back
                await mic()
                await asyncio.sleep(4)
                no_sent = not await fetches_since(nf, '/api/command')
                r0 = gt.get('industrial_mobile_manipulator')
                await answers(cmd, 'yes', 'no')          # command, "yes" to the read-back, then (V7)
                await mic()                              # "no" to "Search the room?"
                st2 = await wait_state(['TASK_INVALID', 'FAILED'], 180)
                await asyncio.sleep(2)
                spoken = (await pg.js('window.__spoken'))[ns:]
                cmds = await fetches_since(nf, '/api/command')
                chs = await fetches_since(nf, '/api/choose')
                record('V6 read-back: "no" sends nothing; "yes" sends the identical /api/command request',
                       no_sent and len(cmds) == 1 and json.loads(cmds[0][1]) == {'text': cmd}
                       and any(x == f'Did you say: {cmd}? Say yes to start.' for x in spoken),
                       f'no -> sent nothing={no_sent}; requests {cmds}; spoken {spoken[:3]}')

                # V7 "Search the room?" answered "no" by voice -> exact message, no motion
                record('V7 red cylinder not seen -> "Search the room?" spoken -> voice "no" -> exact message, no motion',
                       "I can't see the red cylinder. Search the room?" in spoken and st2 == 'TASK_INVALID'
                       and MSG.format('red cylinder') in spoken and chs
                       and json.loads(chs[-1][1]).get('choice_id') == 'search:no' and moved(gt, r0) < 0.005,
                       f'then {st2}; spoken {spoken}; /api/choose {chs}; moved {moved(gt, r0) * 1000:.1f} mm')

                # V8 browser blocks the microphone during auto-listen -> clear message, buttons only
                n_starts = await pg.js('window.__srStarts.length')
                await answers('error:not-allowed')
                await pg.send_command('Pick up the red bottle and put it on the table')
                await wait_state(['WAITING_FOR_USER'], 120)
                await asyncio.sleep(4)
                vm = await voice_msg()
                starts = (await pg.js('window.__srStarts'))[n_starts:]
                btns = await pg.js("document.getElementById('choices').children.length")
                record('V8 microphone blocked -> clear message, no further auto-listen, buttons remain',
                       'denied' in vm and len(starts) == 1 and btns == 2, f'message {vm!r}; recognitions {starts}; buttons {btns}')
                await pg.js("document.getElementById('cancel-btn').click(); true")
                await wait_state(['CANCELLED'], 60)

                allst = await pg.js('window.__srStarts')
                errs = await pg.js('window.__errors')
                record('never listened while speaking; no JavaScript errors',
                       not any(s[0] for s in allst) and not errs,
                       f'{len(allst)} recognitions, any while speaking={any(s[0] for s in allst)}; errors {errs}')

            if 'moveA' in steps:
                # first choice (table_2 west end, 2.7 m from the survey point) gave only 4 of the 5
                # required observations -> correctly UNCERTAIN; table_1 west end is 2.3 m away
                ok = set_pose('red_bottle', 2.55, -2.6, 0.401)
                await asyncio.sleep(3)
                b0 = gt.get('red_bottle')
                record('moveA setup: red bottle moved by Gazebo command to the west end of table_1',
                       ok and abs(b0[0] - 2.55) < 0.02 and abs(b0[1] + 2.6) < 0.02 and b0[3] < 5,
                       f'set_pose ok={ok}; GT {tuple(round(v, 3) for v in b0)}')
                msg = await survey()
                t0 = time.monotonic()
                await pg.send_command('Pick up the red bottle and put it in the placement area')
                st = await wait_state(['COMPLETED', 'FAILED', 'TASK_INVALID', 'WAITING_FOR_USER', 'CANCELLED'], 3000)
                await asyncio.sleep(3)
                b = gt.get('red_bottle')
                cx, cy, sx, sy = PLACEMENT
                on = abs(b[0] - cx) <= sx / 2 and abs(b[1] - cy) <= sy / 2 and abs(b[2] - 0.40) < 0.02
                s = api('/api/status').get('state') or {}
                record('moveA moved bottle (visible from the survey point) picked and placed; GT on area, upright',
                       st == 'COMPLETED' and on and b[3] < 10,
                       f'survey {msg!r}; state {st} after {time.monotonic() - t0:.0f} s; picked {s.get("object_id")}; '
                       f'GT red ({b[0]:.3f}, {b[1]:.3f}, {b[2]:.3f}) tilt {b[3]:.1f} deg, on area={on}')

            if 'moveB' in steps:
                ok = set_pose('red_bottle', 3.45, -2.6, 0.401)
                await asyncio.sleep(3)
                b0 = gt.get('red_bottle')
                r0 = gt.get('industrial_mobile_manipulator')
                record('moveB setup: red bottle moved by Gazebo command to the east end of table_1',
                       ok and abs(b0[0] - 3.45) < 0.02 and abs(b0[1] + 2.6) < 0.02 and b0[3] < 5,
                       f'set_pose ok={ok}; GT {tuple(round(v, 3) for v in b0)}; robot at start '
                       f'{tuple(round(v, 2) for v in r0[:2])}')
                t0 = time.monotonic()
                await pg.send_command('Pick up the red bottle and put it in the placement area')
                st = await wait_state(['WAITING_FOR_USER', 'TASK_INVALID', 'FAILED'], 120)
                await asyncio.sleep(2)
                q = ((api('/api/status').get('state') or {}).get('verification') or {}).get('object') or {}
                btn = await pg.js("[...document.querySelectorAll('#choices button')].map(b => b.textContent)")
                record('moveB not in the list -> "Search the room?" with buttons, robot and arm still',
                       st == 'WAITING_FOR_USER' and q.get('question') == "I can't see the red bottle. Search the room?"
                       and btn == ['Search the room', 'No'] and moved(gt, r0) < 0.005,
                       f'state {st}; question {q.get("question")!r}; buttons {btn}; moved {moved(gt, r0) * 1000:.1f} mm')
                await pg.js("document.querySelector('#choices button[data-choice=\"search:yes\"]').click(); true")
                st = await wait_state(['COMPLETED', 'FAILED', 'TASK_INVALID', 'CANCELLED'], 4000)
                await asyncio.sleep(3)
                b = gt.get('red_bottle')
                cx, cy, sx, sy = PLACEMENT
                on = abs(b[0] - cx) <= sx / 2 and abs(b[1] - cy) <= sy / 2 and abs(b[2] - 0.40) < 0.02
                logs = await pg.js("[...document.querySelectorAll('#log li span')].map(x => x.textContent)"
                                   ".filter(t => t.startsWith('Search viewpoint'))")
                record('moveB search (button) finds it at a later viewpoint, then pick and place; GT on area, upright',
                       st == 'COMPLETED' and on and b[3] < 10 and len(logs) >= 2,
                       f'state {st} after {time.monotonic() - t0:.0f} s; search log {list(reversed(logs))}; '
                       f'GT red ({b[0]:.3f}, {b[1]:.3f}, {b[2]:.3f}) tilt {b[3]:.1f} deg, on area={on}')
    finally:
        chrome.terminate()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--steps', nargs='*', default=['voice'])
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
        print(f'\n{sum(r["pass"] for r in results)}/{len(results)} passed', flush=True)
        with open(os.path.join(ROOT, 'logs', f'm11_{"_".join(args.steps)}.json'), 'w') as fh:
            json.dump(results, fh, indent=1)
    return 0 if results and all(r['pass'] for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())
