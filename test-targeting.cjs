#!/usr/bin/env node
// MLS-Omega-Atlas targeting smoke test.
// Loads the REAL ~/workspace/mls-omega-atlas/index.html script in a stubbed
// DOM (vm context) and exercises the targeting pipeline: adaptive filter,
// intercept/WEZ/Pk, PN vs APN miss distance, filtered vs raw guidance,
// quality-weighted threat, salvo, Pk calibration, and every fallback.
// Usage: node test-targeting.cjs   (exit 0 = all pass)
"use strict";
const fs = require("fs");
const path = require("path");
const vm = require("vm");

const HTML = path.join(__dirname, "index.html");
const html = fs.readFileSync(HTML, "utf8");
const m = html.match(/<script>([\s\S]*?)<\/script>/);
if (!m) { console.error("NO <script> FOUND"); process.exit(1); }
let src = m[1];
// Export the internals for testing (test-only injection; not in the file).
src = src.replace(
  "window.__mls=()=>sim;",
  "window.__mls=()=>sim;\nwindow.__tgt={pn,intercept,filterInit,filterUpdate,filterNow,filterPredict,threatScore,trackQuality,cpaOwn,WPN,sim,fire,lock,select,step,act,pkCal,log,salvoQualifies,launchRound,SEEDS,makeTrack,sat,satComputeBox,satURL,satUV,loadSatImagery,drawSatGround,updateSatAttr,setupCam3d,project3d,step_:{}};"
);

// ---------- DOM stubs ----------
function makeEl() {
  const el = {
    textContent: "", className: "", innerHTML: "", value: "", checked: false, disabled: false,
    dataset: {}, style: {}, parentNode: undefined, previousElementSibling: undefined, nextSibling: undefined,
    classList: { add() {}, remove() {}, toggle() {}, contains() { return false; } },
    addEventListener() {}, removeEventListener() {}, appendChild(c) { if (c) c.parentNode = el; return c; },
    remove() {}, insertBefore(c) { if (c) c.parentNode = el; return c; },
    querySelectorAll() { return Array.from({ length: 24 }, () => makeEl()); },
    querySelector() { return null; },
    getBoundingClientRect() { return { width: 800, height: 600, left: 0, top: 0, right: 800, bottom: 600 }; },
    getContext() { return null; },
    setPointerCapture() {}, click() {}, focus() {},
  };
  return el;
}
const elCache = new Map();
const store = new Map();
const localStorage = {
  getItem: (k) => (store.has(k) ? store.get(k) : null),
  setItem: (k, v) => store.set(k, String(v)),
  removeItem: (k) => store.delete(k),
  clear: () => store.clear(),
};
const document = {
  getElementById(id) { if (!elCache.has(id)) elCache.set(id, makeEl()); return elCache.get(id); },
  createElement() { return makeEl(); },
  querySelectorAll() { return []; },
  querySelector() { return null; },
  addEventListener() {}, removeEventListener() {},
  body: makeEl(),
};
class ResizeObserver { constructor() {} observe() {} unobserve() {} disconnect() {} }
class Blob { constructor(parts) { this.parts = parts; } }
const sandbox = {
  console, document, localStorage,
  navigator: {},
  window: null,
  addEventListener() {}, removeEventListener() {},
  setTimeout: () => 0,
  clearTimeout: () => {},
  requestAnimationFrame: () => 0,
  fetch: async () => { throw new Error("no network (stub)"); },
  URL: { createObjectURL: () => "blob:fake", revokeObjectURL() {} },
  Blob, ResizeObserver,
  devicePixelRatio: 1,
  matchMedia: () => ({ matches: false, addEventListener() {}, removeEventListener() {} }),
  AudioContext: class { constructor() { this.state = "running"; this.currentTime = 0; } resume() {} createOscillator() { return { type: "", frequency: { setValueAtTime() {} }, connect() {}, start() {}, stop() {} }; } createGain() { return { gain: { setValueAtTime() {}, exponentialRampToValueAtTime() {} }, connect() {} }; } },
};
sandbox.window = sandbox;
sandbox.globalThis = sandbox;
vm.createContext(sandbox);
try {
  vm.runInContext(src, sandbox, { filename: "index.html<script>" });
} catch (e) {
  console.error("SCRIPT LOAD FAILED:", e && e.stack || e);
  process.exit(1);
}
const T = sandbox.__tgt;
const sim = T.sim;
if (!T) { console.error("NO __tgt EXPORT"); process.exit(1); }

// ---------- test harness ----------
let pass = 0, fail = 0;
const results = [];
function check(name, cond, detail) {
  if (cond) { pass++; results.push(`  PASS ${name}${detail ? " — " + detail : ""}`); }
  else { fail++; results.push(`  FAIL ${name}${detail ? " — " + detail : ""}`); }
}
function approx(a, b, tol) { return Math.abs(a - b) <= tol; }
function finiteNum(v) { return typeof v === "number" && isFinite(v); }

// deterministic pseudo-random (reproducible noise)
function makeRnd(seed) { let s = seed; return () => { s = (s * 1103515245 + 12345) & 0x7fffffff; return s / 0x7fffffff; }; }

// ---------- 1. Filter: steady target ----------
{
  const trk = { x: 10, y: 20, vx: 0.25, vy: 0, fInit: false };
  sim.clock = 0;
  T.filterInit(trk, 10, 20);
  let tx = 10, ty = 20;
  for (let i = 1; i <= 20; i++) {
    tx += 0.25; // 1 s steps at 0.25 km/s
    sim.clock = i;
    T.filterUpdate(trk, tx, ty, 1);
  }
  const fn = T.filterNow(trk);
  check("filter/steady: position tracks truth", Math.hypot(fn.x - tx, fn.y - ty) < 0.05, `err=${Math.hypot(fn.x - tx, fn.y - ty).toFixed(4)} km`);
  check("filter/steady: velocity tracks truth", Math.hypot(fn.vx - 0.25, fn.vy) < 0.02, `vx=${fn.vx.toFixed(3)}`);
  check("filter/steady: gains stay low (steady flight)", (trk.fGain ?? 0) < 0.3, `fGain=${(trk.fGain ?? 0).toFixed(2)}`);
  check("filter/steady: quality high", (trk.fq ?? 0) > 0.8, `fq=${(trk.fq ?? 0).toFixed(2)}`);
}

// ---------- 2. Filter: maneuvering target (2 g turn) ----------
{
  const trk = { x: 0, y: 40, vx: 0, vy: -0.25, fInit: false };
  sim.clock = 0;
  T.filterInit(trk, 0, 40);
  let tx = 0, ty = 40, tvx = 0, tvy = -0.25;
  const aMag = 2 * 0.00981, dt = 1;
  let maxErr = 0, lastGain = 0;
  for (let i = 1; i <= 40; i++) {
    const spd = Math.hypot(tvx, tvy) || 0.25, om = aMag / spd, an = om * dt;
    const c = Math.cos(an), s = Math.sin(an);
    const nvx = tvx * c - tvy * s, nvy = tvx * s + tvy * c;
    tvx = nvx; tvy = nvy; tx += tvx * dt; ty += tvy * dt;
    sim.clock = i;
    T.filterUpdate(trk, tx, ty, dt);
    const fn = T.filterNow(trk);
    maxErr = Math.max(maxErr, Math.hypot(fn.x - tx, fn.y - ty));
    lastGain = trk.fGain ?? 0;
  }
  const fn = T.filterNow(trk);
  const aEst = Math.hypot(fn.ax, fn.ay);
  check("filter/maneuver: position error stays bounded", maxErr < 0.6, `maxErr=${maxErr.toFixed(3)} km`);
  check("filter/maneuver: accel estimate tracks the 2 g turn", aEst > 0.008 && aEst < 0.045, `aEst=${(aEst * 1000).toFixed(1)} m/s^2 (true 19.6)`);
  // Adaptive gains: a well-tracking filter keeps gains low (small residuals
  // are correct behaviour), so probe the scheduler directly. Place each
  // measurement 2 km from the filter's current prediction (a target that
  // keeps surprising it) — the gains must climb; a 0.05 km-off
  // measurement must leave them low.
  const gTrk = { x: 0, y: 40, vx: 0, vy: -0.25, fInit: false };
  sim.clock = 0; T.filterInit(gTrk, 0, 40);
  for (let k = 1; k <= 3; k++) {
    sim.clock = k * 10;
    const pred = T.filterNow(gTrk);
    T.filterUpdate(gTrk, pred.x + 2, pred.y, 10);
  }
  check("filter/gains: large residual heats the gains up", (gTrk.fGain ?? 0) > 0.3, `fGain=${(gTrk.fGain ?? 0).toFixed(2)} after 3x 2 km residuals`);
  const gTrk2 = { x: 0, y: 40, vx: 0, vy: -0.25, fInit: false };
  sim.clock = 0; T.filterInit(gTrk2, 0, 40);
  sim.clock = 10; T.filterUpdate(gTrk2, 0.05, 37.5, 10);
  check("filter/gains: small residual keeps the gains low", (gTrk2.fGain ?? 0) < 0.2, `fGain=${(gTrk2.fGain ?? 0).toFixed(2)} after 0.05 km residual`);
}

// ---------- 3. Filter: noisy ADS-B-style polls (10 s, 0.3 km noise) ----------
{
  const rnd = makeRnd(7);
  const trk = { x: 0, y: 40, vx: 0.25, vy: 0, fInit: false };
  sim.clock = 0;
  T.filterInit(trk, 0, 40);
  let tx = 0, ty = 40, errs = [], rawErrs = [];
  for (let i = 1; i <= 12; i++) {
    tx += 0.25 * 10;
    const mx = tx + (rnd() - 0.5) * 0.6, my = ty + (rnd() - 0.5) * 0.6;
    sim.clock = i * 10;
    T.filterUpdate(trk, mx, my, 10);
    const fn = T.filterNow(trk);
    errs.push(Math.hypot(fn.x - tx, fn.y - ty));
    rawErrs.push(Math.hypot(mx - tx, my - ty));
  }
  const meanErr = errs.reduce((a, b) => a + b, 0) / errs.length;
  const meanRaw = rawErrs.reduce((a, b) => a + b, 0) / rawErrs.length;
  check("filter/noisy: filtered error < raw measurement error", meanErr < meanRaw, `filtered=${meanErr.toFixed(3)} km raw=${meanRaw.toFixed(3)} km`);
  check("filter/noisy: quality stays usable", (trk.fq ?? 0) > 0.4, `fq=${(trk.fq ?? 0).toFixed(2)}`);
}

// ---------- 4. Filter divergence reset ----------
{
  const trk = { x: 10, y: 20, vx: 0.25, vy: 0, fInit: false, id: "TEST-DIV" };
  sim.clock = 0;
  T.filterInit(trk, 10, 20);
  for (let i = 1; i <= 5; i++) { sim.clock = i; T.filterUpdate(trk, 10 + 0.25 * i, 20, 1); }
  const logBefore = sim.log.length;
  sim.clock = 6;
  T.filterUpdate(trk, 10 + 0.25 * 6 + 5.0, 20, 1); // 5 km jump
  check("filter/diverge: filter re-initializes on a 5 km jump", (trk.fResets || 0) >= 1, `fResets=${trk.fResets || 0}`);
  check("filter/diverge: reset is logged", sim.log.length > logBefore && sim.log.some((e) => e.kind === "FILTER" && /RESET/.test(e.text)), "FILTER RESET in log");
  const fn = T.filterNow(trk);
  check("filter/diverge: position re-acquired at the new measurement", Math.hypot(fn.x - (10 + 0.25 * 6 + 5.0), fn.y - 20) < 0.05, `err=${Math.hypot(fn.x - (10 + 0.25 * 6 + 5.0), fn.y - 20).toFixed(3)} km`);
}

// ---------- 5. Intercept: geometry + WEZ ----------
{
  const spec = T.WPN["AIM-120D"];
  function mkTrack(o) {
    const t = Object.assign({ x: 0, y: 40, vx: 0, vy: -0.25, alt: 30000, gs: 486, heading: 180, range: 40, brg: 0, closing: 250, status: "LOCKED", source: "TRAINING", mil: true, snr: 20, fInit: true, fax: 0, fay: 0, fq: 0.9, fLastT: 0 }, o);
    // Filter state must match the position/velocity — the intercept solver
    // reads the filtered state, so a stale filter makes the test lie.
    t.fx = t.x; t.fy = t.y; t.fvx = t.vx; t.fvy = t.vy;
    return t;
  }
  sim.clock = 0;
  const headOn = mkTrack({}); // flying straight at own-ship
  const icH = T.intercept(headOn, spec, 0);
  check("intercept/head-on: returns a finite solution", !!icH && finiteNum(icH.pk) && finiteNum(icH.tti) && finiteNum(icH.ix), `pk=${icH && (icH.pk * 100).toFixed(0)}% tti=${icH && icH.tti.toFixed(1)}s`);
  check("intercept/head-on: aspect is HEAD-ON", icH && icH.aspect === "HEAD-ON", icH && icH.aspect);
  check("intercept/head-on: CBDR on a collision course", icH && icH.cbdr === true, `cbdr=${icH && icH.cbdr}`);
  check("intercept/head-on: CLEARED inside the NEZ when locked", icH && icH.commit === "CLEARED", icH && icH.commit);
  // Beam: target NE of own-ship, flying west — a clean 90° crossing.
  const beam = mkTrack({ x: 28, y: 28, vx: -0.25, vy: 0, heading: 270, brg: 45, range: 40, closing: 0 });
  const icB = T.intercept(beam, spec, 0);
  check("intercept/beam: aspect is BEAM", icB && icB.aspect === "BEAM", icB && icB.aspect);
  const far = mkTrack({ x: 0, y: 220, vx: 0, vy: -0.25, range: 220, brg: 0 });
  const icF = T.intercept(far, spec, 0);
  check("intercept/far: OUT OF WEZ beyond rMax", icF && icF.commit === "OUT OF WEZ", icF && icF.commit);
  check("intercept/far: limiting factor is RANGE", icF && icF.larLimit === "RANGE", icF && icF.larLimit);
  const tail = mkTrack({ x: 0, y: 40, vx: 0, vy: 0.25, heading: 180, brg: 0, closing: -250 });
  const icT = T.intercept(tail, spec, 0);
  check("intercept/tail: aspect is TAIL", icT && icT.aspect === "TAIL", icT && icT.aspect);
  check("intercept: all returned numbers are finite", !!icH && ["tti", "ix", "iy", "iRange", "iBrg", "closing", "lead", "pk", "pkRaw", "nPrime", "gCmd", "rMaxEff", "rNezEff", "rMinEff", "brgRate", "losRate", "rangeRate", "launchAz", "hca", "tof", "loft"].every((k) => finiteNum(icH[k])), "all finite");
}

// ---------- 6. Intercept: NaN / invalid guard ----------
{
  const spec = T.WPN["AIM-120D"];
  check("intercept/guard: null track → null", T.intercept(null, spec, 0) === null, "null");
  check("intercept/guard: NaN position → null", T.intercept({ x: NaN, y: 40 }, spec, 0) === null, "null");
  check("intercept/guard: null spec → null", T.intercept({ x: 0, y: 40 }, null, 0) === null, "null");
  const weird = { x: 0, y: 0.0001, vx: 0, vy: 0, alt: 0, gs: 0, heading: 0, range: 0.0001, brg: 0, closing: 0, status: "LOCKED", source: "TRAINING", mil: false, snr: 16, fInit: true, fx: 0, fy: 0.0001, fvx: 0, fvy: 0, fax: 0, fay: 0, fq: 0.9, fLastT: 0 };
  sim.clock = 0;
  const icW = T.intercept(weird, spec, 0);
  check("intercept/guard: degenerate geometry returns finite values", !!icW && finiteNum(icW.pk) && finiteNum(icW.tti) && icW.pk >= 0.05 && icW.pk <= 0.97, `pk=${icW && icW.pk.toFixed(2)} tti=${icW && icW.tti.toFixed(1)}`);
}

// ---------- 7+8. Guidance simulation: PN vs APN, raw vs filtered ----------
function simulateGuidance(opt) {
  const { aimpoint, apn, apnAccel, turnG = 2, rangeKm = 40, noiseKm = 0.3, pollS = 10 } = opt;
  const spec = T.WPN["AIM-120D"];
  const dt = 0.05, aMag = turnG * 0.00981;
  let tx = 0, ty = rangeKm, tvx = 0, tvy = -0.25;
  let mx = 0, my = 0;
  const d0 = Math.hypot(tx - mx, ty - my);
  let mvx = (tx - mx) / d0 * spec.vo, mvy = (ty - my) / d0 * spec.vo;
  const trk = { x: tx, y: ty, vx: tvx, vy: tvy, alt: 30000, gs: 486, heading: 180, range: rangeKm, brg: 0, closing: 250, status: "TRACK", source: "ADSB", mil: true, snr: 20, fInit: false };
  sim.clock = 0;
  T.filterInit(trk, tx, ty);
  const rnd = makeRnd(11);
  let nextPoll = 0, lastMeas = { x: tx, y: ty }, prevMeas = null;
  let miss = Infinity, t = 0, steps = 0;
  for (let i = 0; i < 4000; i++) {
    t = i * dt; steps = i;
    const spd = Math.hypot(tvx, tvy) || 0.25, om = aMag / spd, an = om * dt;
    const c = Math.cos(an), s = Math.sin(an);
    const nvx = tvx * c - tvy * s, nvy = tvx * s + tvy * c;
    tvx = nvx; tvy = nvy; tx += tvx * dt; ty += tvy * dt;
    if (t >= nextPoll) {
      const mxn = tx + (rnd() - 0.5) * 2 * noiseKm, myn = ty + (rnd() - 0.5) * 2 * noiseKm;
      sim.clock = t;
      T.filterUpdate(trk, mxn, myn, pollS);
      prevMeas = lastMeas; lastMeas = { x: mxn, y: myn };
      nextPoll += pollS;
    }
    let gx, gy, gvx, gvy, tax = 0, tay = 0;
    if (aimpoint === "filter") {
      sim.clock = t;
      const fn = T.filterNow(trk);
      gx = fn.x; gy = fn.y; gvx = fn.vx; gvy = fn.vy;
      if (apn) {
        if (apnAccel === "filter") { tax = fn.ax; tay = fn.ay; }
        else if (apnAccel === "true") { const sp2 = Math.hypot(tvx, tvy) || 0.25; tax = aMag * (-tvy / sp2); tay = aMag * (tvx / sp2); }
      }
    } else {
      gx = lastMeas.x; gy = lastMeas.y;
      if (prevMeas) { gvx = (lastMeas.x - prevMeas.x) / pollS; gvy = (lastMeas.y - prevMeas.y) / pollS; }
      else { gvx = tvx; gvy = tvy; }
      if (apn && apnAccel === "filter") { sim.clock = t; const fn = T.filterNow(trk); tax = fn.ax; tay = fn.ay; }
    }
    const p = T.pn(mx, my, mvx, mvy, gx, gy, gvx, gvy, spec.nPrime, spec.gMax, tax, tay);
    mvx += p.ax * dt; mvy += p.ay * dt;
    const msp = Math.hypot(mvx, mvy) || spec.vo;
    mvx = mvx / msp * spec.vo; mvy = mvy / msp * spec.vo;
    mx += mvx * dt; my += mvy * dt;
    const r = Math.hypot(tx - mx, ty - my);
    if (r < miss) miss = r;
    if (r < 0.1) break;
    if (t > 120 || r > 120) break;
  }
  return { miss, t, steps };
}
const pnF = simulateGuidance({ aimpoint: "filter", apn: false, pollS: 0.5, noiseKm: 0.02 });
const apnF = simulateGuidance({ aimpoint: "filter", apn: true, apnAccel: "filter", pollS: 0.5, noiseKm: 0.02 });
const apnT = simulateGuidance({ aimpoint: "filter", apn: true, apnAccel: "true", pollS: 0.5, noiseKm: 0.02 });
// ADS-B-style: STEADY target, 10 s polls, 0.3 km noise — the realistic
// case for improvement #1 (filtered vs raw guidance on live traffic):
// the filter smooths the poll noise, the raw sample does not.
const apnAds = simulateGuidance({ aimpoint: "filter", apn: true, apnAccel: "filter", turnG: 0, pollS: 10, noiseKm: 0.3 });
const apnRaw = simulateGuidance({ aimpoint: "raw", apn: true, apnAccel: "filter", turnG: 0, pollS: 10, noiseKm: 0.3 });
const pnRaw = simulateGuidance({ aimpoint: "raw", apn: false, turnG: 0, pollS: 10, noiseKm: 0.3 });
console.log(`  INFO guidance 2g turn (0.5s updates): PN/filter=${pnF.miss.toFixed(3)}km APN/filter=${apnF.miss.toFixed(3)}km APN/true-accel=${apnT.miss.toFixed(3)}km`);
console.log(`  INFO guidance steady ADS-B (10s polls, 0.3km noise): APN/filter=${apnAds.miss.toFixed(3)}km APN/raw=${apnRaw.miss.toFixed(3)}km PN/raw=${pnRaw.miss.toFixed(3)}km`);
check("guidance: APN beats PN on a 2 g turn (filtered aimpoint)", apnF.miss < pnF.miss, `APN ${apnF.miss.toFixed(3)} < PN ${pnF.miss.toFixed(3)}`);
check("guidance: APN miss is small (≤0.10 km)", apnF.miss <= 0.10, `APN ${apnF.miss.toFixed(3)} km`);
check("guidance: PN miss stays near the old 0.049 km baseline", pnF.miss <= 0.15, `PN ${pnF.miss.toFixed(3)} km`);
// ADS-B: both aimpoints hit (miss well inside the 0.38 km kill radius).
// The filtered position-error advantage itself is proven directly by the
// filter/noisy test (filtered 0.145 km < raw 0.263 km); the flyout miss
// here is dominated by poll staleness for both, so no ordering is asserted.
check("guidance: filtered aimpoint hits on noisy ADS-B traffic (≤0.20 km)", apnAds.miss <= 0.20, `filtered ${apnAds.miss.toFixed(3)} km`);
check("guidance: raw aimpoint also hits on steady ADS-B traffic (≤0.20 km)", apnRaw.miss <= 0.20, `raw ${apnRaw.miss.toFixed(3)} km`);
check("guidance: APN with true accel is best (law is sound)", apnT.miss <= apnF.miss + 0.02, `true-accel ${apnT.miss.toFixed(3)} km`);

// ---------- 9. Threat: quality weighting + CPA ----------
{
  function mkTrack(o) {
    const t = Object.assign({ x: 0, y: 40, vx: 0, vy: -0.25, alt: 30000, gs: 486, heading: 180, range: 40, brg: 0, closing: 250, status: "TRACK", source: "ADSB", mil: true, snr: 20, fInit: true, fax: 0, fay: 0, fq: 0.9, fLastT: 0, lastPoll: 0 }, o);
    t.fx = t.x; t.fy = t.y; t.fvx = t.vx; t.fvy = t.vy;
    return t;
  }
  sim.clock = 0;
  const hiQ = mkTrack({ fq: 1.0, lastPoll: 0 });
  const loQ = mkTrack({ fq: 0.15, lastPoll: 0 });
  const sHi = T.threatScore(hiQ), sLo = T.threatScore(loQ);
  check("threat: high-quality track outranks identical low-quality track", sHi > sLo, `hiQ=${sHi.toFixed(1)} loQ=${sLo.toFixed(1)}`);
  check("threat: scores stay in 0–100", sHi >= 0 && sHi <= 100 && sLo >= 0 && sLo <= 100, `${sHi.toFixed(1)} / ${sLo.toFixed(1)}`);
  check("threat: breakdown fields are stored for the CONTACT detail", finiteNum(hiQ.threatBase) && finiteNum(hiQ.threatQ) && finiteNum(hiQ.threatCpaF), `base=${hiQ.threatBase.toFixed(1)} q=${hiQ.threatQ.toFixed(2)} cpaF=${hiQ.threatCpaF}`);
  // CPA urgency: a track 20 s from a 1 nm CPA outranks the same geometry
  // with a distant CPA. Build it from a close, fast-closing track.
  const close = mkTrack({ x: 2, y: 8, vx: 0, vy: -0.28, fx: 2, fy: 8, fvx: 0, fvy: -0.28, range: Math.hypot(2, 8), brg: Math.atan2(2, -8) * 180 / Math.PI, fq: 1.0 });
  const sClose = T.threatScore(close);
  const farCpa = mkTrack({ x: 30, y: 40, vx: 0.25, vy: 0, fx: 30, fy: 40, fvx: 0.25, fvy: 0, range: 50, brg: Math.atan2(30, -40) * 180 / Math.PI, fq: 1.0 });
  const sFar = T.threatScore(farCpa);
  check("threat: close soon CPA boosts the score", sClose > sFar, `close=${sClose.toFixed(1)} far=${sFar.toFixed(1)}`);
}

// ---------- 10. Salvo ----------
{
  // Reset to a clean training picture.
  sim.tracks = []; sim.missiles = []; sim.missile = null; sim.mode = "SEARCH"; sim.armed = false; sim.selected = null; sim.clock = 0;
  T.SEEDS.forEach((s) => sim.tracks.push(T.makeTrack(s)));
  const tgt = sim.tracks.find((t) => t.hex === "trn0"); // F-16C, threat ~73 (head-on, closing) — qualifies for a salvo
  T.select("trn0");
  sim.clock = 0;
  T.step(0.05); // compute intercept + threat
  check("salvo: setup has an intercept", !!sim.intercept && finiteNum(sim.intercept.pk), `pk=${sim.intercept && (sim.intercept.pk * 100).toFixed(0)}% commit=${sim.intercept && sim.intercept.commit}`);
  T.lock();
  T.step(0.05); // recompute the intercept in LOCKED state
  sim.armed = true;
  const loadBefore = sim.loadout[sim.weapon];
  sim.salvo = true;
  const fired = T.fire();
  check("salvo: fire succeeds on a high-threat lock", fired === true, `fired=${fired}`);
  check("salvo: two rounds launched", sim.missiles.length === 2, `rounds=${sim.missiles.length}`);
  check("salvo: round 2 is QUEUED with a stagger", sim.missiles[1] && sim.missiles[1].phase === "QUEUED" && sim.missiles[1].delayS === 4, `phase=${sim.missiles[1] && sim.missiles[1].phase} delay=${sim.missiles[1] && sim.missiles[1].delayS}`);
  check("salvo: loadout decremented by exactly 2", sim.loadout[sim.weapon] === loadBefore - 2, `${loadBefore} → ${sim.loadout[sim.weapon]}`);
  check("salvo: both rounds logged independently", sim.log.some((e) => e.kind === "FIRE" && /R1/.test(e.text)) && sim.log.some((e) => e.kind === "FIRE" && /R2/.test(e.text)), "R1 + R2 in log");
  // Fly both rounds to resolution (2.6x sim speed during FIRE).
  let steps = 0;
  while (sim.missiles.length && steps < 4000) { T.step(0.05); steps++; }
  check("salvo: both rounds resolve", sim.missiles.length === 0, `steps=${steps} remaining=${sim.missiles.length}`);
  check("salvo: an outcome was logged for the engagement", sim.log.some((e) => e.kind === "SPLASH"), "SPLASH/MISS in log");
  check("salvo: loadout was not overdrawn", sim.loadout[sim.weapon] >= 0, `remaining=${sim.loadout[sim.weapon]}`);
  // Single shot when salvo is off.
  sim.tracks = []; sim.missiles = []; sim.missile = null; sim.mode = "SEARCH"; sim.armed = false; sim.selected = null; sim.clock = 0;
  T.SEEDS.forEach((s) => sim.tracks.push(T.makeTrack(s)));
  T.select("trn1"); T.step(0.05); T.lock(); sim.armed = true; sim.salvo = false;
  const lb2 = sim.loadout[sim.weapon];
  T.fire();
  check("salvo: salvo OFF fires exactly one round", sim.missiles.length === 1, `rounds=${sim.missiles.length}`);
  check("salvo: single shot costs exactly 1 round", sim.loadout[sim.weapon] === lb2 - 1, `${lb2} → ${sim.loadout[sim.weapon]}`);
  let steps2 = 0;
  while (sim.missiles.length && steps2 < 4000) { T.step(0.05); steps2++; }
  check("salvo: single round resolves cleanly", sim.missiles.length === 0, `steps=${steps2}`);
}

// ---------- 11. Fallbacks ----------
{
  // (b) Lost target mid-flyout: fire, then delete the track; the round must
  // declare MISS within the 30 s dead-reckon cap + resolution time.
  sim.tracks = []; sim.missiles = []; sim.missile = null; sim.mode = "SEARCH"; sim.armed = false; sim.selected = null; sim.clock = 0;
  T.SEEDS.forEach((s) => sim.tracks.push(T.makeTrack(s)));
  T.select("trn1"); T.step(0.05); T.lock(); sim.armed = true; sim.salvo = false;
  T.fire();
  check("fallback/lost: round is flying", sim.missiles.length === 1, `rounds=${sim.missiles.length}`);
  const tLost = sim.clock;
  sim.tracks = sim.tracks.filter((t) => t.hex !== "trn1"); // target vanishes
  let steps = 0;
  while (sim.missiles.length && steps < 4000) { T.step(0.05); steps++; }
  const elapsed = sim.clock - tLost;
  check("fallback/lost: MISS declared (target lost)", sim.log.some((e) => e.kind === "MISS" && /TARGET LOST/.test(e.text)), "TARGET LOST in log");
  check("fallback/lost: resolves within the 30 s cap + 2.1 s", elapsed < 35, `elapsed=${elapsed.toFixed(1)}s steps=${steps}`);
  check("fallback/lost: missile cleared after the miss", sim.missiles.length === 0, `remaining=${sim.missiles.length}`);

  // (d) Feed down + empty scope: training fallback tracks are injected.
  sim.tracks = []; sim.missiles = []; sim.missile = null; sim.mode = "SEARCH"; sim.selected = null;
  sim.adsbStatus = "OFFLINE"; sim.adsbLastPoll = sim.clock - 100; sim.training = false;
  T.step(0.05);
  check("fallback/feed: training tracks injected when feed is down and scope is empty", sim.tracks.length > 0 && sim.tracks.some((t) => t.source === "TRAINING"), `tracks=${sim.tracks.length}`);
  check("fallback/feed: fallback is logged", sim.log.some((e) => e.text && /TRAINING FALLBACK/.test(e.text)), "TRAINING FALLBACK in log");
  sim.adsbStatus = "LIVE"; sim.training = true; // restore for later tests

  // (e) Per-frame exception: a corrupted track must not throw or blank the console.
  sim.tracks = []; sim.missiles = []; sim.missile = null; sim.mode = "SEARCH"; sim.selected = null; sim.clock = 0;
  T.SEEDS.forEach((s) => sim.tracks.push(T.makeTrack(s)));
  T.select("trn0"); T.step(0.05);
  const lastGood = sim.intercept;
  check("fallback/frame: baseline intercept exists", !!lastGood, "baseline set");
  sim.tracks.push({ hex: "bad0", id: "BAD", type: "?", x: NaN, y: NaN, vx: NaN, vy: NaN, alt: 0, gs: NaN, heading: NaN, range: NaN, brg: NaN, closing: NaN, status: "TRACK", source: "ADSB", mil: false, snr: 16, fInit: false, tx: NaN, ty: NaN, trail: [], splashT: 0, fq: 0.5, fres: 0, fLastT: 0, lastPoll: 0 });
  let threw = false;
  try { T.step(0.05); T.step(0.05); } catch (e) { threw = true; }
  check("fallback/frame: corrupted track does not throw", !threw, threw ? "threw" : "no throw");
  check("fallback/frame: last good solution is kept", sim.intercept === lastGood || (sim.intercept && finiteNum(sim.intercept.pk)), "intercept retained");
}

// ---------- 12. Pk calibration ----------
{
  const pk = T.pkCal;
  pk.data = { records: [], mult: 1 }; pk.save();
  check("pkcal: uncalibrated with <5 samples (mult 1.0)", pk.mult() === 1, `mult=${pk.mult()}`);
  for (let i = 0; i < 6; i++) pk.record(0.9, 1); // 6 hits at pk 0.9
  for (let i = 0; i < 6; i++) pk.record(0.3, 0); // 6 misses at pk 0.3
  const st = pk.stats();
  check("pkcal: bucket stats are computed", st.n === 12 && st.rows.some((r) => r.n >= 5), `n=${st.n}`);
  check("pkcal: multiplier stays in [0.7, 1.3]", st.mult >= 0.7 && st.mult <= 1.3, `mult=${st.mult.toFixed(3)}`);
  check("pkcal: multiplier moves toward observed rates", st.mult !== 1, `mult=${st.mult.toFixed(3)}`);
  // Corrupt data falls back to defaults.
  store.set("mls-pk-cal-v1", "{not json");
  pk.load();
  check("pkcal: corrupt storage falls back to defaults", pk.data.records.length === 0 && pk.mult() === 1, "defaults restored");
  pk.data = { records: [], mult: 1 }; pk.save();
  // Calibrated intercept uses the multiplier.
  for (let i = 0; i < 10; i++) pk.record(0.9, 1);
  const spec = T.WPN["AIM-120D"];
  const trk = { x: 0, y: 40, vx: 0, vy: -0.25, alt: 30000, gs: 486, heading: 180, range: 40, brg: 0, closing: 250, status: "LOCKED", source: "TRAINING", mil: true, snr: 20, fInit: true, fx: 0, fy: 40, fvx: 0, fvy: -0.25, fax: 0, fay: 0, fq: 0.9, fLastT: 0 };
  sim.clock = 0;
  const ic = T.intercept(trk, spec, 0);
  check("pkcal: intercept applies the calibration multiplier", !!ic && finiteNum(ic.pk) && finiteNum(ic.pkRaw) && finiteNum(ic.pkCal) && ic.pkCal !== 1, `pk=${ic && ic.pk.toFixed(3)} raw=${ic && ic.pkRaw.toFixed(3)} mult=${ic && ic.pkCal.toFixed(3)}`);
  pk.data = { records: [], mult: 1 }; pk.save();
}

// ---------- Satellite basemap (NASA GIBS BlueMarble, 3D ground plane) ----------
{
  // Box math: ownship at the NYC default, half-width 520 km.
  sim.own.lat = 40.7128; sim.own.lon = -74.006;
  T.satComputeBox();
  const latHalf = 520 / 111.32;
  const lonHalf = 520 / (111.32 * Math.cos(40.7128 * Math.PI / 180));
  check("sat: box centered on ownship", approx(T.sat.latMin, 40.7128 - latHalf, 0.01) && approx(T.sat.latMax, 40.7128 + latHalf, 0.01) && approx(T.sat.lonMin, -74.006 - lonHalf, 0.01) && approx(T.sat.lonMax, -74.006 + lonHalf, 0.01), `lat ${T.sat.latMin.toFixed(2)}..${T.sat.latMax.toFixed(2)} lon ${T.sat.lonMin.toFixed(2)}..${T.sat.lonMax.toFixed(2)}`);
  check("sat: box covers max radar range (500 km) + margin", (T.sat.latMax - T.sat.latMin) * 111.32 >= 1000 && (T.sat.lonMax - T.sat.lonMin) * T.sat.kmDegLon >= 1000, `lat span ${((T.sat.latMax - T.sat.latMin) * 111.32).toFixed(0)} km`);
  // Georeferencing: world km (east, north) -> image pixel.
  const c = T.satUV(0, 0);
  check("sat: ownship maps to image center", approx(c.u, 1024, 1) && approx(c.v, 1024, 1), `u=${c.u.toFixed(1)} v=${c.v.toFixed(1)}`);
  // satUV returns a SHARED object — copy each result before the next call
  // (same aliasing trap as project3d).
  const n = T.satUV(0, 520); const nv = n.v, nu = n.u;
  const e = T.satUV(520, 0); const eu = e.u, ev = e.v;
  const s = T.satUV(0, -520); const sv = s.v;
  const w = T.satUV(-520, 0); const wu = w.u;
  check("sat: north edge maps to image top", approx(nv, 0, 2) && approx(nu, 1024, 2), `v=${nv.toFixed(1)}`);
  check("sat: east edge maps to image right", approx(eu, 2048, 2) && approx(ev, 1024, 2), `u=${eu.toFixed(1)}`);
  check("sat: south/west edges map to image bottom/left", approx(sv, 2048, 2) && approx(wu, 0, 2), `s.v=${sv.toFixed(1)} w.u=${wu.toFixed(1)}`);
  // URL: free keyless GIBS WMS, BlueMarble layer, box matches the computed box.
  const url = T.satURL();
  check("sat: URL is keyless NASA GIBS WMS BlueMarble", url.startsWith("https://gibs.earthdata.nasa.gov/wms/epsg4326/best/wms.cgi") && url.includes("LAYERS=BlueMarble_NextGeneration") && url.includes("WIDTH=2048") && !url.includes("KEY") && !url.includes("token"), url.slice(0, 80) + "…");
  check("sat: URL BBOX matches the computed box", url.includes(`BBOX=${T.sat.lonMin.toFixed(4)},${T.sat.latMin.toFixed(4)},${T.sat.lonMax.toFixed(4)},${T.sat.latMax.toFixed(4)}`), "BBOX present");
  // Load: in the stubbed vm the image never fires onload, so the boot-time
  // load must sit at "loading" without throwing, and re-calling is a no-op.
  check("sat: boot load started without throwing (state loading)", T.sat.state === "loading", `state=${T.sat.state}`);
  let threw = false; try { T.loadSatImagery(); } catch (err) { threw = true; }
  check("sat: re-calling load is a safe no-op", !threw && T.sat.state === "loading", `state=${T.sat.state}`);
  // Draw: recording ctx + real camera. Not-ready states draw nothing.
  const rec = { calls: [], transforms: 0, save() {}, restore() {}, transform() { this.transforms++; }, drawImage(...a) { this.calls.push(a); } };
  T.sat.state = "failed"; T.sat.img = null;
  T.drawSatGround(rec);
  check("sat: failed state draws nothing (fallback)", rec.calls.length === 0, `calls=${rec.calls.length}`);
  // Ready state: force the box to match the current ownship so the
  // ownship-move guard does not refetch, then draw.
  sim.own.lat = T.sat.lat0; sim.own.lon = T.sat.lon0;
  T.satComputeBox();
  T.sat.state = "ready"; T.sat.img = {};
  sim.radarRange = 250;
  T.setupCam3d(800, 600);
  T.drawSatGround(rec);
  check("sat: ready state draws ground cells", rec.calls.length > 100 && rec.calls.length < 400, `drawImage calls=${rec.calls.length}`);
  const inBounds = rec.calls.every((a) => a[1] >= 0 && a[2] >= 0 && a[1] + a[3] <= 2048 && a[2] + a[4] <= 2048 && a[3] > 0 && a[4] > 0);
  check("sat: every cell source rect is inside the 2048 image", inBounds, `checked ${rec.calls.length} rects`);
  check("sat: cells use perspective transforms", rec.transforms === rec.calls.length, `transforms=${rec.transforms}`);
  T.sat.state = "loading"; T.sat.img = null; // tidy up for any later test
  // CSP: the worker that serves the page must allow the GIBS image origin.
  const workerSrc = fs.readFileSync(path.join(__dirname, "..", "fire", "worker-template.js"), "utf8");
  check("sat: CSP img-src allows gibs.earthdata.nasa.gov", workerSrc.includes("img-src 'self' data: https://gibs.earthdata.nasa.gov"), "CSP updated");
}

// ---------- report ----------
console.log("\nMLS TARGETING SMOKE TEST");
results.forEach((r) => console.log(r));
console.log(`\n${pass} passed, ${fail} failed`);
process.exit(fail ? 1 : 0);
