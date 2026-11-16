#!/usr/bin/env python3
"""M7/M8 extras through the real website (headless Chrome over DevTools), against the running system
(./start_major_project.sh). Checks the camera panel, the 3D-view button, the microphone button, the
live transcript and the voice error messages.

Voice: headless Chrome cannot capture audio, so a FAKE SpeechRecognition (installed before the page
loads) emits the same events a real one would (start, interim/final results, errors, end). The page
code under test is unchanged. Real microphone input, audible speech and the Gazebo window can only
be checked manually.
"""
import asyncio
import json
import os
import subprocess
import sys
import tempfile
import time
import urllib.request

import websockets

sys.path.insert(0, os.path.dirname(__file__))
from test_m5_website import CHROME, SPEECH_RECORDER, Page  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
URL = 'http://127.0.0.1:8000'
PROBES = """
window.__errors = [];
window.addEventListener('error', (e) => window.__errors.push(String(e.message)));
window.__fetches = [];
const __f = window.fetch;
window.fetch = (u, o) => { window.__fetches.push([String(u), o && o.body ? String(o.body) : '']); return __f(u, o); };
"""
FAKE_SR = """
class FakeSR {
  constructor() { window.__rec = this; this.lang = ''; }
  start() { setTimeout(() => this.onstart && this.onstart(), 50); }
  stop() { setTimeout(() => this.onend && this.onend(), 50); }
  emit(text, isFinal) {
    const alt = { transcript: text, confidence: 0.9 };
    const res = Object.assign([alt], { isFinal });
    this.onresult && this.onresult({ resultIndex: 0, results: [res] });
  }
  fail(code) { this.onerror && this.onerror({ error: code }); setTimeout(() => this.onend && this.onend(), 50); }
}
window.SpeechRecognition = FakeSR;
window.webkitSpeechRecognition = FakeSR;
"""
NO_SR = "delete window.SpeechRecognition; delete window.webkitSpeechRecognition;" \
        "Object.defineProperty(window, 'webkitSpeechRecognition', {value: undefined});"


def api(path, data=None):
    req = urllib.request.Request(URL + path, method='POST' if data is not None else 'GET',
                                 data=json.dumps(data).encode() if data is not None else None,
                                 headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.load(r)


async def open_page(ws, extra_scripts):
    pg = Page(ws)
    await pg.cmd('Page.enable')
    for src in [SPEECH_RECORDER, PROBES, *extra_scripts]:
        await pg.cmd('Page.addScriptToEvaluateOnNewDocument', source=src)
    await pg.cmd('Page.navigate', url=URL)
    await pg.wait("document.getElementById('conn').textContent === 'Connected'", 30)
    return pg


async def new_target(port):
    req = urllib.request.Request(f'http://127.0.0.1:{port}/json/new?about:blank', method='PUT')
    t = json.load(urllib.request.urlopen(req))
    return t['webSocketDebuggerUrl']


async def run(record):
    tmp = tempfile.mkdtemp(prefix='chrome_')
    port = 9335
    chrome = subprocess.Popen([CHROME, '--headless', '--no-sandbox', f'--remote-debugging-port={port}',
                               f'--user-data-dir={tmp}', '--window-size=1280,1700', 'about:blank'],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    gz_pids = []
    try:
        for _ in range(50):
            try:
                urllib.request.urlopen(f'http://127.0.0.1:{port}/json/version')
                break
            except OSError:
                await asyncio.sleep(0.2)
        # ------------------------------------------------ page with a fake recogniser
        async with websockets.connect(await new_target(port), max_size=None) as ws:
            pg = await open_page(ws, [FAKE_SR])

            # camera panel
            await pg.js("document.getElementById('cam-btn').click(); true")
            ok = await pg.wait("document.getElementById('cam-img').naturalWidth === 320", 40)
            st0 = api('/api/camera/status')
            await asyncio.sleep(10)
            st1 = api('/api/camera/status')
            fps = (st1['frames_encoded'] - st0['frames_encoded']) / 10.0
            dims = await pg.js("[document.getElementById('cam-img').naturalWidth,"
                               " document.getElementById('cam-img').naturalHeight]")
            status_txt = await pg.js("document.getElementById('cam-status').textContent")
            record('camera panel shows the annotated stream (320x240, display only)',
                   bool(ok) and dims == [320, 240] and st1['subscribed'] and fps > 0,
                   f'image {dims}, backend subscribed={st1["subscribed"]}, clients={st1["clients"]}, '
                   f'measured {fps:.1f} fps (wall), panel says {status_txt!r}')
            shot = await pg.cmd('Page.captureScreenshot', format='png')
            import base64
            with open(os.path.join(ROOT, 'logs', 'm7_ui.png'), 'wb') as fh:
                fh.write(base64.b64decode(shot['data']))
            await pg.js("document.getElementById('cam-btn').click(); true")
            await asyncio.sleep(4)
            st2 = api('/api/camera/status')
            record('camera stream stops when hidden (no ROS subscription without viewers)',
                   st2['clients'] == 0 and not st2['subscribed'],
                   f'after hiding: clients={st2["clients"]}, subscribed={st2["subscribed"]}')

            # 3D view button
            await pg.js("document.getElementById('gz-btn').click(); true")
            m1 = await pg.wait("(() => { const t = [...document.querySelectorAll('#log li span')]"
                               ".map(s => s.textContent).find(x => /3D view/.test(x)); return t; })()", 30)
            r = api('/api/gazebo/open', {})
            gz_pids = r.get('pids', [])
            record('Open 3D view starts one Gazebo GUI and never a second one',
                   m1 is not None and ('opening' in m1 or 'already open' in m1)
                   and r['status'] == 'already_open',
                   f'first click -> {m1!r}; second request -> {r["status"]} {gz_pids}')

            idle_hidden = await pg.js("getComputedStyle(document.getElementById('listening')).display === 'none'")
            record('listening indicator is not shown while idle', idle_hidden, f'hidden while idle={idle_hidden}')
            # voice: press to talk, live transcript, final -> command box, no auto-execute
            prev_task = await pg.js("document.getElementById('task-id').textContent")
            n_fetch = await pg.js('window.__fetches.length')
            await pg.js("document.getElementById('readback-toggle').checked = false; true")  # M11: plain dictation here
            await pg.js("document.getElementById('mic-btn').click(); true")
            listening = await pg.wait("getComputedStyle(document.getElementById('listening')).display !== 'none'", 5)
            await pg.js("window.__rec.emit('pick up the yel', false); true")
            interim = await pg.js("document.getElementById('transcript').textContent")
            spoken = 'Pick up the yellow cup and put it in the placement area'
            await pg.js(f"window.__rec.emit({json.dumps(spoken)}, true); window.__rec.stop(); true")
            await asyncio.sleep(3)
            box = await pg.js("document.getElementById('cmd-input').value")
            new_fetches = (await pg.js('window.__fetches'))[n_fetch:]
            sent = [f for f in new_fetches if '/api/command' in f[0]]
            still_same_task = await pg.js("document.getElementById('task-id').textContent") == prev_task
            stopped = await pg.js("getComputedStyle(document.getElementById('listening')).display === 'none'")
            record('mic: listening indicator, live transcript, final text into the box, not sent',
                   bool(listening) and interim == 'pick up the yel' and box == spoken and not sent
                   and still_same_task and stopped,
                   f'listening shown={bool(listening)}; interim transcript {interim!r}; command box '
                   f'{box!r}; /api/command calls {len(sent)}; indicator hidden after end={stopped}')

            # voice errors
            msgs = {}
            for code in ('not-allowed', 'no-speech', 'network', 'audio-capture'):
                await pg.js("document.getElementById('mic-btn').click(); true")
                await pg.wait("getComputedStyle(document.getElementById('listening')).display !== 'none'", 5)
                await pg.js(f"window.__rec.fail({json.dumps(code)}); true")
                await asyncio.sleep(0.5)
                msgs[code] = await pg.js("document.getElementById('voice-msg').textContent")
            record('voice error messages (denied mic, no speech, service error, no microphone)',
                   'denied' in msgs['not-allowed'] and 'No speech' in msgs['no-speech']
                   and 'could not be reached' in msgs['network'] and 'No microphone' in msgs['audio-capture'],
                   json.dumps(msgs))

            # M11: auto-send was replaced by read-back ("Did you say ...? Say yes to start."); that
            # path and its identical /api/command request are tested in test_m11_voice_search.py
            errs = await pg.js('window.__errors')
            record('no JavaScript errors on the page', not errs, f'errors: {errs}')

        # ------------------------------------------------ page in a browser without speech recognition
        async with websockets.connect(await new_target(port), max_size=None) as ws:
            pg = await open_page(ws, [NO_SR])
            disabled = await pg.js("document.getElementById('mic-btn').disabled")
            msg = await pg.js("document.getElementById('voice-msg').textContent")
            await pg.send_command('Pick up the yellow cup and put it in the placement area')
            st = await pg.wait("['TASK_INVALID','FAILED','COMPLETED','WAITING_FOR_USER'].includes("
                               "document.getElementById('state-label').textContent) && "
                               "document.getElementById('state-label').textContent", 120)
            record('unsupported browser: mic disabled with a message, typing still works',
                   disabled and 'not supported' in msg and st == 'TASK_INVALID',
                   f'mic disabled={disabled}; message {msg!r}; typed command result {st}')
    finally:
        chrome.terminate()
        try:
            chrome.wait(timeout=5)
        except subprocess.TimeoutExpired:
            chrome.kill()
        for p in gz_pids:                      # close the GUI this test opened
            try:
                os.killpg(os.getpgid(p), 15)
            except (ProcessLookupError, PermissionError):
                pass


def main():
    results = []

    def record(name, ok, detail):
        results.append({'name': name, 'pass': bool(ok), 'detail': detail})
        print(f'{"PASS" if ok else "FAIL"}  {name}: {detail}', flush=True)
    try:
        asyncio.run(run(record))
    finally:
        print(f'\n{sum(r["pass"] for r in results)}/{len(results)} passed', flush=True)
        with open(os.path.join(ROOT, 'logs', 'm7_ui_extras.json'), 'w') as fh:
            json.dump(results, fh, indent=1)
    return 0 if results and all(r['pass'] for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())
