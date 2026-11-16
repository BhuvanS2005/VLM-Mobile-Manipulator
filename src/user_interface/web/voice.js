// Hands-free voice replies (display/input only). A voice or UI failure never reaches the robot:
// every answer goes through the same backend endpoints as the buttons (/api/choose, /api/command,
// /api/cancel), so language understanding, verification and the safety supervisor still decide.
//
// - Questions (which table, "Search the room?", read-back of a voice command) are spoken; the
//   page listens automatically AFTER the speech ends (never while speaking), once the user has
//   clicked the mic once in this session.
// - Answers are matched directly against a fixed vocabulary (no language model) and accepted
//   only while a question is pending. "stop" / "cancel" work in every state, but only as the
//   whole utterance.
// - Unclear or silent: re-ask once, then wait (buttons stay as a fallback).
'use strict';

const VOCAB = {
  'yes': 'yes', 'no': 'no',
  'table 1': 'table 1', 'table one': 'table 1', 'table 2': 'table 2', 'table two': 'table 2',
  'the other one': 'other', 'the other table': 'other', 'other table': 'other',
  'left': 'left', 'right': 'right', 'the table on the left': 'left', 'the table on the right': 'right',
  'stop': 'stop', 'cancel': 'cancel',
};

function normalise(text) {
  return String(text || '').toLowerCase().replace(/[^a-z0-9 ]+/g, ' ').replace(/\s+/g, ' ').trim();
}

// Pure: (utterance, question) -> {action, ...} or {action: 'none', reason}.
// question: null | {kind: 'search'|'destination'|'readback', choices: [{id, label}]}
function matchAnswer(text, question) {
  const word = VOCAB[normalise(text)];
  if (word === 'stop' || word === 'cancel') return { action: 'cancel', word };
  if (!word) return { action: 'none', reason: question ? 'unclear' : 'no question' };
  if (!question) return { action: 'none', reason: 'no question' };
  if (question.kind === 'search' || question.kind === 'readback') {
    if (word === 'yes') return { action: 'yes' };
    if (word === 'no') return { action: 'no' };
    return { action: 'none', reason: 'unclear' };
  }
  if (question.kind === 'destination') {
    if (word === 'table 1' || word === 'table 2') {
      const c = (question.choices || []).find((x) => normalise(x.label) === word);
      return c ? { action: 'choose', id: c.id } : { action: 'none', reason: 'unclear' };
    }
    if (word === 'other' || word === 'left' || word === 'right') return { action: 'choose', id: `ref:${word}` };
    return { action: 'none', reason: 'unclear' };
  }
  return { action: 'none', reason: 'unclear' };
}

const Voice = {
  session: false,        // the user clicked the mic once: re-listening needs no click
  listening: false,
  rec: null,
  question: null,        // pending question (from the task state, or a local read-back)
  asked: 0,              // re-ask counter for the current question (max one re-ask)
  readback: null,        // command text waiting for "yes"
  hooks: null,           // {post, log, toast, speak, state, setInput, submit}
  lastQuestionKey: '',
  micAfterSpeech: false, // mic pressed while the robot was speaking: listen when it ends

  init(hooks) { this.hooks = hooks; },

  SR() { return window.SpeechRecognition || window.webkitSpeechRecognition; },

  msg(text, isError) {
    const el = document.getElementById('voice-msg');
    if (el) { el.textContent = text || ''; el.className = 'voice-msg' + (isError ? ' error' : ''); }
  },

  setListening(on) {
    this.listening = on;
    document.getElementById('listening').hidden = !on;
    const b = document.getElementById('mic-btn');
    b.classList.toggle('active', on);
    b.setAttribute('aria-pressed', String(on));
    b.textContent = on ? 'Stop' : 'Mic';
  },

  // question from the task state (backend): which destination / search the room
  onState(st) {
    try {
      const v = (st && st.verification) || {};
      let q = null;
      if (st && st.state === 'WAITING_FOR_USER') {
        if ((v.object || {}).choices && v.object.choices.length) q = { kind: 'search', choices: v.object.choices, text: v.object.question };
        else if ((v.destination || {}).choices && v.destination.choices.length) q = { kind: 'destination', choices: v.destination.choices, text: st.message };
      }
      if (this.readback && !q) q = { kind: 'readback', text: `Did you say: ${this.readback}? Say yes to start.` };
      const key = q ? `${st.task_id}|${q.kind}` : '';
      if (key !== this.lastQuestionKey) { this.asked = 0; this.lastQuestionKey = key; }
      this.question = q;
    } catch (e) { this.msg(`Voice error: ${e.message}. Use the buttons.`, true); }
  },

  // called by speak() when an utterance has finished: listen only if a question is pending
  speechEnded() {
    try {
      if (this.listening) return;
      if (window.speechSynthesis && window.speechSynthesis.speaking) return;   // never while speaking
      if (this.micAfterSpeech) {          // e.g. "stop" pressed during a status announcement
        this.micAfterSpeech = false;
        this.listen(this.question ? 'answer' : 'command');
        return;
      }
      if (!this.session || !this.question) return;
      this.listen('answer');
    } catch (e) { this.msg(`Voice error: ${e.message}. Use the buttons.`, true); }
  },

  micClick() {
    if (this.listening && this.rec) { try { this.rec.stop(); } catch (e) { /* ignore */ } return; }
    this.session = true;               // one click per session unlocks hands-free re-listening
    if (window.speechSynthesis && window.speechSynthesis.speaking) {
      this.micAfterSpeech = true;         // listen as soon as the speech ends (never while speaking)
      this.msg('I will listen when I finish speaking...', false);
      return;
    }
    this.listen(this.question ? 'answer' : 'command');
  },

  listen(mode) {
    const Cls = this.SR();
    if (!Cls) { this.msg('Voice input is not supported in this browser. Use the buttons or type.', false); return; }
    let rec;
    try {
      rec = new Cls();
      rec.lang = 'en-IN';
      rec.interimResults = true;
      rec.continuous = false;
      rec.maxAlternatives = 1;
    } catch (e) { this.msg(`Voice input could not start: ${e.message}. Use the buttons.`, true); return; }
    this.rec = rec;
    let heard = null, failed = false;
    rec.onstart = () => { this.setListening(true); this.msg(mode === 'answer' ? 'Listening for your answer...' : 'Listening for a command...', false); };
    rec.onresult = (ev) => {
      let interim = '';
      for (let i = ev.resultIndex; i < ev.results.length; i++) {
        const r = ev.results[i];
        if (r.isFinal) heard = String(r[0].transcript || '').trim(); else interim += r[0].transcript;
      }
      document.getElementById('transcript').textContent = (heard || interim).trim();
    };
    rec.onerror = (ev) => {
      if (ev.error === 'aborted') return;
      failed = true;
      const table = (typeof VOICE_ERRORS !== 'undefined') ? VOICE_ERRORS : {};
      if (ev.error === 'not-allowed' || ev.error === 'service-not-allowed') {
        this.session = false;          // the browser blocks listening: buttons only
        this.msg(`${table[ev.error] || 'The microphone is blocked.'} I cannot listen automatically; use the buttons.`, true);
      } else if (ev.error === 'no-speech' && mode === 'answer') {
        failed = false;                // silence while a question is pending: re-ask once (onend)
      } else {
        this.msg(table[ev.error] || `Speech recognition error (${ev.error}). Use the buttons or type.`, true);
      }
    };
    rec.onend = () => {
      this.setListening(false);
      if (failed) return;
      try { this.handle(heard, mode); } catch (e) { this.msg(`Voice error: ${e.message}. Use the buttons.`, true); }
    };
    try { rec.start(); } catch (e) { this.setListening(false); this.msg(`Voice input could not start: ${e.message}. Use the buttons.`, true); }
  },

  async handle(text, mode) {
    const h = this.hooks;
    const q = this.question;
    if (text) h.log('info', `Voice: "${text}"`);
    document.getElementById('transcript').textContent = text || '';
    if (mode === 'command' && !q) {
      if (!text) { this.msg('No command was recognised. Press Mic and try again.', false); return; }
      const m = matchAnswer(text, null);
      if (m.action === 'cancel') { await this.cancel(m.word); return; }
      if (m.action === 'none' && VOCAB[normalise(text)]) {            // e.g. "yes" with nothing to answer
        this.msg('No question is waiting for an answer.', false);
        return;
      }
      h.setInput(text);
      if (document.getElementById('readback-toggle').checked) {
        this.readback = text;
        this.onState(h.state());
        h.speak(this.question.text, true);                               // ask, then listen
      } else {
        this.msg('Recognised. Check the text and press Send.', false);
      }
      return;
    }
    const m = matchAnswer(text, q);
    if (m.action === 'cancel') { await this.cancel(m.word); return; }
    if (!q) { this.msg('No question is waiting for an answer.', false); return; }
    if (m.action === 'none') {                                           // unclear or silence
      if (this.asked < 1) {
        this.asked += 1;
        h.speak(`Sorry, I did not understand. ${q.text}`, true);         // re-ask once (listens again after)
      } else {
        this.msg('I still did not understand. Please use the buttons, or press Mic to answer.', false);
      }
      return;
    }
    if (q.kind === 'readback') {
      const cmd = this.readback;
      this.readback = null;
      this.onState(h.state());
      if (m.action === 'yes') { this.msg('Starting.', false); h.submit(cmd); }
      else { this.msg('OK, the command was not sent.', false); }
      return;
    }
    const st = h.state() || {};
    const id = q.kind === 'search' ? (m.action === 'yes' ? 'search:yes' : 'search:no') : m.id;
    const r = await h.post('/api/choose', { task_id: st.task_id, choice_id: id, source: 'voice' });
    h.log(r.accepted ? 'info' : 'warning', `Voice answer: ${r.message}`);
    if (!r.accepted) this.msg(r.message, true); else this.msg('', false);
  },

  async cancel(word) {
    this.readback = null;
    const r = await this.hooks.post('/api/cancel', { source: `voice "${word}"` });
    this.hooks.log('warning', r.message);
    this.msg(r.success ? 'Cancel sent.' : r.message, !r.success);
  },
};

window.Voice = Voice;
window.matchAnswer = matchAnswer;
