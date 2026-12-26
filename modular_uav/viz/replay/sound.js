// The sound of the pages: a short effect for what you press, and the hum of the rotors while a flight plays.
// The hum follows the recorded rotor speeds: up to twelve rotors, spread over the structure, each one a tone at its own turning
// frequency, and under them the hiss of the air. The balance of the two is that of a recorded mini quadcopter (freesound 383904),
// with less of the highest hiss. A closer camera is louder. It is there to sound right, and nothing is measured from it.
// The effects in sounds/ are computed, not recorded: rendered for this project with earshot (github.com/Leonxlnx/earshot).
// On by default. The speaker in the bar has the volume, M turns it off, and the panel "Show" of a flight switches each kind of
// sound; this browser remembers all of it. Browsers allow sound only after the first click or key. That counts for the page that
// was clicked, so the sound lives in the window around the pages (shell.html), and goes on from one page to the next.
const EFFECTS = {                                        // loudness of each file in sounds/
  tick: 0.45, press: 0.5, on: 0.5, off: 0.5, open: 0.3, close: 0.4, switch: 0.5, snap: 0.5, launch: 0.6, done: 0.6, fail: 0.6,
  dock: 0.7, land: 0.9, crash: 0.45,
};
const HOVER = 15.7;                                      // krpm of a hovering Crazyflie, where the hum has its normal loudness
const VOICES = 12, LOUD = 0.042, HISS = 0.95;            // rotors that sound, how loud they are together, and the hiss against the tones
// The harmonics of one turn. Two blades pass in it, so the even ones carry the tone; the odd ones come from blades that are not quite alike.
const TURN = [0, 0.34, 1, 0.1, 0.72, 0.07, 0.24, 0.04, 0.2, 0.03, 0.08, 0.02, 0.08, 0.01, 0.03, 0.01, 0.03];

// The window around the pages, or this page when it was opened inside somebody else's
export const home = (() => { try { return self !== top && top.replayShell ? top : window; } catch { return window; } })();
const clamp = (x, a, b) => Math.min(Math.max(x, a), b), video = new URLSearchParams(location.search).get("video") === "1";
const buffers = new Map(), played = new Map();
const kept = (key, other) => { try { return JSON.parse(localStorage.getItem(key)) ?? other; } catch { return other; } };
const keep = (key, value) => { try { localStorage.setItem(key, JSON.stringify(value)); } catch { /* storage off */ } };
export const KINDS = { rotors: "Rotors", air: "Air", events: "Events", buttons: "Buttons" };
const USUAL = 0.7, quiet = new Set(kept("replay-quiet", []));                  // the volume to begin with, and the kinds that are switched off
let on = !video && kept("replay-sound", 1) !== 0, volume = clamp(kept("replay-volume", USUAL), 0, 1), ctx = null, out = null, loading = null, hum = null;
const loud = () => 0.65 * (volume / USUAL) ** 2;                               // squared: the middle of the slider sounds half as loud

function load() {                                        // about 90 kB, once, when the page has nothing better to do
  loading ??= Promise.all(Object.keys(EFFECTS).map(async (name) => {
    try {
      const file = await (await fetch(new URL(`sounds/${name}.mp3`, import.meta.url))).arrayBuffer();
      buffers.set(name, await new OfflineAudioContext(1, 1, 48000).decodeAudioData(file));
    } catch { /* the page works without it */ }
  }));
}
function wake() {
  if (!on) return false;
  if (!ctx) {
    ctx = home.replayAudio ??= new home.AudioContext(); out = new GainNode(ctx, { gain: loud() });
    out.connect(new DynamicsCompressorNode(ctx, { threshold: -12, ratio: 6 })).connect(ctx.destination);
  }
  if (ctx.state === "suspended") ctx.resume();
  load();
  return true;
}
if (on) { (window.requestIdleCallback ?? setTimeout)(load); if (home.replayAudio) wake(); }
addEventListener("pagehide", () => { hum = null; out?.disconnect(); ctx = out = null; });         // the next page makes its own
for (const event of ["pointerdown", "keydown"]) addEventListener(event, wake, { capture: true, passive: true });

export const soundLevel = () => (on ? volume : 0);
export function toggleSound() {
  on = !on; keep("replay-sound", +on);
  if (on) { if (!volume) setVolume(USUAL); wake(); sound("on"); } else { hum?.stop(); hum = null; ctx?.suspend(); }
}
export function setVolume(v) {
  volume = clamp(v, 0, 1); keep("replay-volume", volume);
  if (!on && volume) { on = true; keep("replay-sound", 1); }
  if (wake()) out.gain.setTargetAtTime(loud(), ctx.currentTime, 0.02);
}
export const heard = (kind) => !quiet.has(kind);
export function hear(kind, yes) { yes ? quiet.delete(kind) : quiet.add(kind); keep("replay-quiet", [...quiet]); }
export function sound(name, { level = 1, wait = 0, kind = "buttons" } = {}) {
  if (!heard(kind) || !wake() || !buffers.has(name)) return;
  const now = ctx.currentTime + wait;
  if (now - (played.get(name) ?? -1) < 0.03) return;     // a structure that breaks in ten places is one crash
  played.set(name, now);
  const source = new AudioBufferSourceNode(ctx, { buffer: buffers.get(name), playbackRate: 0.96 + 0.08 * Math.random() });
  source.connect(new GainNode(ctx, { gain: EFFECTS[name] * level })).connect(out);
  source.start(now);
}

// ------------------------------------------------------------------ the hum
export class Hum {                                       // also rendered without a page, to listen to a whole flight at once
  constructor(ctx, out, run) {
    const all = 4 * run.n, count = Math.min(all, VOICES), step = all / count, wave = new PeriodicWave(ctx, { real: new Float32Array(TURN.length), imag: Float32Array.from(TURN) });
    Object.assign(this, { ctx, run, near: null });
    this.bus = new GainNode(ctx, { gain: 0 });
    this.bus.connect(out);
    this.bus.connect(new ConvolverNode(ctx, { buffer: echo(ctx) })).connect(new GainNode(ctx, { gain: 0.5 })).connect(out);      // a small lab around it
    this.voices = Array.from({ length: count }, (_, v) => {
      const osc = new OscillatorNode(ctx, { periodicWave: wave, frequency: 1, detune: 14 * Math.sin(2.4 * v) }), gain = new GainNode(ctx, { gain: 0 }), pan = new StereoPannerNode(ctx);
      osc.connect(gain).connect(pan).connect(this.bus); osc.start();
      return { osc, gain, pan, rotor: Math.floor(v * step) + (step % 4 ? 0 : v % 4) };
    });
    this.air = new GainNode(ctx, { gain: 0 }); this.rush = new BiquadFilterNode(ctx, { type: "highpass", frequency: 1100, Q: 0.4 });
    this.wind = new AudioBufferSourceNode(ctx, { buffer: hiss(ctx), loop: true });
    this.wind.connect(this.rush).connect(new BiquadFilterNode(ctx, { type: "lowpass", frequency: 7000, Q: 0.3 })).connect(this.air).connect(this.bus); this.wind.start();
  }
  // t in s of the flight; speed of the playback: a slower one is lower, as on a slowed tape; camera: a three.js camera in the world frame
  update(t, speed = 1, camera = null) {
    const { run, ctx } = this, now = ctx.currentTime, frame = Math.min(Math.round(t * run.rate), run.K - 1) * run.F;
    const omega = frame + run.blocks.omega.off, pose = frame + run.blocks.pose.off, pitch = Math.sqrt(speed), e = camera?.matrixWorldInverse.elements;
    let air = 0, far = 0;
    for (const v of this.voices) {
      const krpm = run.data[omega + v.rotor], p = pose + 7 * (v.rotor >> 2), [x, y, z] = run.data.subarray(p, p + 3), power = Math.min((krpm / HOVER) ** 3, 2.5);
      const slow = krpm < 4 ? 0.22 : 0.03, hertz = Math.max((krpm * 1000) / 60, 40) * pitch;           // s: a rotor that stops winds down
      if (this.near == null) v.osc.frequency.value = hertz;                                            // the first moment: no sweep up from silence
      v.osc.frequency.setTargetAtTime(hertz, now, slow);
      v.gain.gain.setTargetAtTime(heard("rotors") ? power : 0, now, slow);
      if (e) {
        const side = e[0] * x + e[4] * y + e[8] * z + e[12], away = Math.hypot(side, e[1] * x + e[5] * y + e[9] * z + e[13], e[2] * x + e[6] * y + e[10] * z + e[14]);
        v.pan.pan.setTargetAtTime(clamp((1.6 * side) / away, -0.85, 0.85), now, 0.05); far += away / this.voices.length;
      }
      air += power / this.voices.length;
    }
    this.near ??= far;
    const level = LOUD * clamp(e ? this.near / far : 1, 0.35, 2) * (1 + 0.12 * Math.log2(run.n)) / Math.sqrt(this.voices.length);
    this.air.gain.setTargetAtTime(heard("air") ? HISS * air * Math.sqrt(this.voices.length) : 0, now, air < 0.1 ? 0.22 : 0.06); this.rush.frequency.setTargetAtTime(1100 * pitch, now, 0.06);
    const g = this.bus.gain; g.cancelScheduledValues(now); g.setTargetAtTime(level, now, 0.05);
    g.setTargetAtTime(0, now + 0.3, 0.06);               // no frame for 0.3 s, as in a hidden tab: silence
  }
  stop() {
    const now = this.ctx.currentTime;
    this.bus.gain.cancelScheduledValues(now); this.bus.gain.setTargetAtTime(0, now, 0.1);
    for (const s of [this.wind, ...this.voices.map((v) => v.osc)]) s.stop(now + 0.6);
  }
}
function noise(ctx, seconds, channels, shape) {
  const b = new AudioBuffer({ length: Math.round(seconds * ctx.sampleRate), numberOfChannels: channels, sampleRate: ctx.sampleRate });
  for (let c = 0; c < channels; c++) { const d = b.getChannelData(c); for (let i = 0; i < d.length; i++) d[i] = (2 * Math.random() - 1) * shape(i / ctx.sampleRate); }
  return b;
}
const hiss = (ctx) => noise(ctx, 3, 2, () => 1), echo = (ctx) => noise(ctx, 0.35, 2, (t) => Math.exp(-t / 0.07) * Math.min(t / 0.004, 1));

function happened(run, was, t) {                         // what the recording says happened since the last frame
  const now = (at) => at > was && at <= t;
  for (const e of run.man.events) {
    if (!now(e.t)) continue;
    if (e.label === "SNAP") for (let i = 0; i < Math.min(run.n - 1, 4); i++) sound("dock", { level: 1 / (1 + 0.6 * i), wait: i * 0.045, kind: "events" });
    else if (e.label !== "STOPPED") sound(e.label.startsWith("BREAK") ? "crash" : "fail", { kind: "events" });          // the end itself is quiet
  }
  if (run.man.phases.some((p) => (p.phase === "LAND" || p.phase === "HOME") && now(p.t1))) sound("land", { kind: "events" });
}
export const flightSound = {
  // The browser lets a page sound from the start when the page before was used; else the first click or key wakes it
  start(run) { if (wake() && ctx.state === "running" && hum?.run !== run && run.blocks.omega) { hum?.stop(); hum = new Hum(ctx, out, run); } },
  stop() { hum?.stop(); hum = null; },
  update(run, t, was, speed, camera) { this.start(run); if (ctx?.state !== "running") return; hum?.update(t, speed, camera); happened(run, was, t); },
};
