# MLS-Ω Atlas — Targeting Algorithms

A complete, self-contained reference for the fire-control targeting pipeline in
`index.html` (the single-file console app), plus the Cloudflare Worker that
serves it (`worker-template.js`) and the deploy script (`deploy-fire.py`).

Live at **https://fire.xyqen.com** — a real-time fire-control console with an
AESA radar scope, live ADS-B air traffic, 3D tracking, an intercept solver,
and a weapons simulation. This document covers **only the targeting
algorithms** (estimation, threat ranking, intercept geometry, guidance, kill
probability, salvo logic, and the failure fallbacks). It is a simulation:
missile speeds, weapon ranges, and the Pk model are sim values, not
classified or validated weapon data. Own-ship is a fixed reference point at
the origin.

**Version:** targeting upgrade, deployed 2026-12-06 (fire worker deployment
`2b112bf4c8124e7fa953404fdf42071c`). Smoke test: **63/63 pass**
(`test-targeting.cjs`, Node, loads the real `index.html` in a VM).

---

## 1. Coordinate system and units

- **Frame:** local tangent plane, own-ship at the origin `(0, 0)`.
- **Axes:** `x` east, `y` north-inverted (screen-style): a heading `h` (degrees,
  clockwise from north) gives velocity `(sin h, −cos h) × speed`.
  `polar(r, brg) = (sin brg, −cos brg) × r`.
- **Distances:** kilometres (km). **Speeds:** km/s internally; knots (kt) for
  display (`gs` = ground speed in kt; 1 kt = 0.514 m/s). **Angles:** degrees
  for bearings/headings, radians internally where noted.
- **Time:** `sim.clock` is simulation seconds. During FIRE the missile time
  step is `mdt = dt × 2.6` (2.6× sim speed); otherwise `mdt = dt`.
- **Bearings:** `atan2(x, −y)` in degrees, wrapped to `[0, 360)`.
  `shortest(a, b)` is the signed smallest angular difference, `wrap()` keeps
  an angle in `[0, 360)`.

Track sources: `"TRAINING"` (6 fictional scripted tracks, exact state known
every frame) and `"ADSB"` (live aircraft from the ADS-B proxy, noisy,
~10 s polls). The guidance source depends on the track type — see §6.

---

## 2. Tracking filter — adaptive alpha-beta-gamma (g-h)

One filter per track. It estimates position, velocity, and acceleration from
position measurements, and dead-reckons between them. It is the state
estimator everything else reads.

### State

Per track `t`: filtered position `(t.fx, t.fy)`, velocity `(t.fvx, t.fvy)`,
acceleration `(t.fax, t.fay)`, quality `t.fq`, residual `t.fres`, gain state
`t.fGain`, accel-jump smoother `t.fAccelJump`, update count `t.fUpdates`,
reset count `t.fResets`, last-update clock `t.fLastT`, init flag `t.fInit`.

### Initialise — `filterInit(t, mx, my)`

```
fx = mx,  fy = my,  fvx = t.vx || 0,  fvy = t.vy || 0,  fax = fay = 0
fq = 0.6, fres = 0, fInit = true, fLastT = sim.clock
fGain = 0, fAccelJump = 0, fUpdates = 0, fResets = 0
```

### Update — `filterUpdate(t, mx, my, dt)` (gated to ≤ 2 Hz)

Updates are accepted only when `sim.clock − fLastT ≥ 0.5 s`. `dt` is clamped
to `[0.5, 30] s`. (The ≤ 2 Hz gate and dt clamp are load-bearing: calling the
filter every frame corrupted velocity estimates — a bug fixed 2026-12-06.)

**Predict** (constant-acceleration model):

```
px = fx + fvx·dt + ½·fax·dt²        py = fy + fvy·dt + ½·fay·dt²
pvx = fvx + fax·dt                 pvy = fvy + fay·dt
rx = mx − px,  ry = my − py        (measurement residual)
res = √(rx² + ry²)
```

**Divergence reset** (see §10): if `res > 3.0 km` and `fUpdates > 2`, the
filter is re-initialised from the measurement (`filterInit`), `fResets`
increments, and a `FILTER RESET` event is logged. A diverged filter never
poisons guidance.

**Adaptive gains** (maneuver-adaptive g-h). The gain state `fGain ∈ [0, 1]`
is driven by the *normalised* residual:

```
resN    = res / (1 + 0.25·dt)
gTarget = resN > 0.9 ? 1 : resN > 0.45 ? 0.6 : resN > 0.2 ? 0.3 : 0
fGain   = clamp(fGain + clamp(gTarget − fGain, −0.08, +0.12), 0, 1)
```

So gains rise at most 0.12 per update (fast enough to catch a maneuver,
slow enough not to chase noise) and fall at most 0.08 per update. Gains
interpolate between a steady-flight set and a maneuver set:

```
AL = 0.45 + 0.30·g      (position gain:  0.45 steady → 0.75 maneuver)
BE = 0.20 + 0.25·g      (velocity gain:  0.20 steady → 0.45 maneuver)
GA = 0.03 + 0.09·g      (accel gain:     0.03 steady → 0.12 maneuver)
```

**Correct:**

```
aPrev = √(fax² + fay²)
fx  = px + AL·rx                    fy  = py + AL·ry
fvx = pvx + BE·rx/dt                fvy = pvy + BE·ry/dt
fax += GA·rx/dt²                    fay += GA·ry/dt²
```

**Accel cap:** `|a| ≤ 0.04 km/s²` (≈ 40 m/s² ≈ 4 g). If the estimate exceeds
it, it is scaled back to the cap. This is why the filter cannot track a
training track's hard weave (up to ~12 g) — see §6 for how guidance handles
that.

**Bookkeeping:**

```
fAccelJump = 0.7·fAccelJump + 0.3·| |a_new| − aPrev |   (smoothed accel instability)
fq   = clamp(1 − res/(1 + 0.25·dt), 0.1, 1)             (quality from residual)
fres = res,  fLastT = sim.clock,  fUpdates++
```

### Dead-reckon — `filterNow(t)`

Returns the filter state propagated to the current clock (no measurement
needed):

```
dt = clamp(sim.clock − fLastT, 0, 30)
x  = fx + fvx·dt + ½·fax·dt²,   y  = fy + fvy·dt + ½·fay·dt²
vx = fvx + fax·dt,              vy = fvy + fay·dt
ax = fax, ay = fay
```

If the filter never initialised (`!fInit`), it returns the **raw** track
state `(t.x, t.y, t.vx, t.vy, ax = ay = 0)` — the explicit raw fallback.

### Predict — `filterPredict(t, s)`

Same constant-acceleration propagation as `filterNow`, but `s` seconds into
the future (used for the 10/20/30 s prediction markers on the scope).

### Measured behaviour (smoke test)

- Steady target: position error 0.0000 km, velocity tracks truth.
- 2 g sustained turn: max position error 0.050 km; accel estimate
  18.8 m/s² vs true 19.6 m/s².
- Noisy ADS-B polls (10 s, ±0.3 km noise): filtered error 0.145 km vs raw
  measurement error 0.263 km — the filter nearly halves the error.
- 5 km jump: filter re-initialises (`fResets = 1`, logged), position
  re-acquired exactly at the new measurement.
- Gain scheduling: 3× 2 km residuals drive `fGain` above 0.3; a 0.05 km
  residual keeps it below 0.2.

---

## 3. Track quality — `trackQuality(t)`

A 0–1 score combining filter residual and update age. Returns 0.5 if the
filter never initialised.

```
q = clamp(1 − fres/(1 + 0.25·dt_since_update), 0.1, 1)   (from filterNow/fq)
age = sim.clock − fLastT
if age > 10 s:  q *= max(0.1, 1 − (age − 10)/60)        (stale data degrades)
```

Quality gates the APN accel (§6), weights the threat score (§4), and is
shown in the CONTACT detail.

---

## 4. Threat score — `threatScore(t)` (quality-weighted, CPA-aware)

0–100. Drives the track sort order and the top-threat designation.

```
clsN = clamp(closing / 500, 0, 1)          closing in m/s
rngN = 1 − clamp(range / 250, 0, 1)        range in km
spdN = clamp(gs / 600, 0, 1)               gs in kt
aspN = aspect < 45° ? 1 : aspect < 100° ? 0.6 : 0.3
       (aspect = |shortest(brg, heading + 180)| — 0° is head-on)
milF = mil ? 1 : 0.55
base = 100 · (0.42·clsN + 0.28·rngN + 0.12·spdN + 0.18·aspN) · (0.7 + 0.3·milF)
```

**Quality weighting** (added 2026-12-06): the base score is multiplied by
`(0.55 + 0.45·q)` where `q` is track quality (§3). A high-quality track
scores up to 1.0× its base; a poor-quality track (q = 0.1) scores 0.595×.
A ghost track can no longer outrank a solid one.

**CPA urgency** (added 2026-12-06): if the closest point of approach is
actually close (`dCpa < 3.7 nm`, the RA range), a multiplier applies:

```
tCpa ≤ 30 s  →  ×1.25      tCpa ≤ 60 s  →  ×1.15
tCpa ≤ 120 s →  ×1.05      otherwise    →  ×1.00
```

A threat 30 s out outranks the same geometry 3 min out. A distant CPA is
never urgent no matter how soon it is.

```
score = clamp(base · (0.55 + 0.45·q) · cpaF, 0, 100)
```

The breakdown is stored on the track (`t.threatBase`, `t.threatQ`,
`t.threatCpaF`, `t.threatCpa`) and shown in the CONTACT detail so the score
is explainable.

**Measured:** an identical track at quality 1.0 scores 59.6 vs 36.8 at
quality 0.15; a close-soon CPA scores 94.7 vs 58.5 for the same geometry
with a distant CPA.

---

## 5. Intercept solver — `intercept(t, spec, jam)`

Solves the lead-pursuit geometry for a weapon `spec` against track `t`
using the **filtered** state (`filterNow`). Returns `null` on invalid input
(null track/spec, non-finite coordinates, `vo ≤ 0`) — never NaN in the UI.
All output numbers are clamped to finite values (non-finite → 0, bad
Pk → 0.5).

### Lead pursuit (collision-course quadratic)

```
target predicted position at time-to-intercept tti:
  ix = fx + fvx·tti + ½·fax·tti²,   iy = fy + fvy·tti + ½·fay·tti²
```

`tti` solves the quadratic for the missile (average speed `Vo`) to meet the
target's predicted path — the standard collision-course solution, with the
target's filtered acceleration included. `tti` is clamped to `[1, 480] s`.
The intercept point `(ix, iy)` is the aimpoint the missile is initially
launched toward.

### Geometry

```
R      = range to the filtered target position (km)
iBrg   = bearing to the intercept point
tgtHdg = heading from the filtered velocity
aspOff = |shortest(iBrg, tgtHdg + 180)|
aspect = aspOff < 40° ? "HEAD-ON" : aspOff < 100° ? "BEAM" : "TAIL"
closing rate Vc from the filtered velocity (m/s)
brgRate (LOS rate, °/s) and rangeRate (true dR/dt, m/s)
```

**CBDR (constant bearing, decreasing range)** — the classic collision
indicator:

```
cbdr = |brgRate| < 0.15°/s  AND  rangeRate > 50 m/s
```

### WEZ / LAR (weapon engagement zone / launch acceptability region)

Effective ranges scale with aspect, altitude, and target speed:

```
aspF = HEAD-ON 1.30, BEAM 1.05, TAIL 0.85
altF = 1 + 0.12 · min(1, alt / 40000)          (up to ×1.12)
spdF = max(0.55, 1 − 0.30 · (tgtMs / mslMs))   (fast target shrinks the WEZ)
rMaxEff = rMax · aspF · altF · spdF
rNezEff = rNez · aspF · altF · spdF
rMinEff = rMin · (1.25 if TAIL)                (tail shots need more room)
```

**G-limit:** required lateral accel `aReq = |N · Vc · λ̇|` (N = adapted
navigation constant, Vc = closing rate, λ̇ = LOS rate) vs the weapon's
`aMax = gMax · 9.81`. **Limiting factor** is `RANGE`, `G-LIMIT`, or
`ASPECT` — whichever binds first.

**Navigation constant adaptation:** `N' = nPrime + 0.3` if HEAD-ON,
`+ 0.4` if `R < 40 km`.

### Pk model (multiplicative)

```
pk = 0.95 · fRange · fAsp · fMan · fTime · fJam · fSnr,   clamped to [0.05, 0.97]
fRange = R > rNezEff ? exp(−((R − rNezEff)/(rMaxEff − rNezEff))²)
       : R < rMinEff ? 0.55 : 1
fAsp   = HEAD-ON 1.0, BEAM 0.85, TAIL 0.72
         (IR-only AIM-9X: TAIL 1.0, BEAM 0.85, HEAD-ON 0.8)
fMan   = 1 − min(0.35, (aTmag / (gMax·9.81)) · 0.5)
fTime  = tti > 120 ? 0.85 : tti > 60 ? 0.92 : 1
fJam   = 1 − min(0.25, jam / 400)
fSnr   = snr < 12 ? 0.94 : 1
```

The returned Pk is then multiplied by the calibration multiplier (§8):
`pk = pkRaw · pkCal`, also clamped to `[0.05, 0.97]`. The solver returns
`pk`, `pkRaw`, and `pkCal` separately so the UI can show the calibration
effect.

### Commit decision (LOCKED only)

```
R < rMinEff            → "TOO CLOSE"
R > rMaxEff            → "OUT OF WEZ"
jam > 62               → "NO SHOOT" (jammed)
aReq > aMax            → "NO SHOOT" (G-limit)
in NEZ + pk ≥ 0.68 + tti < 90   → "CLEARED"
pk ≥ 0.5               → "MARGINAL"
otherwise              → "NO SHOOT"
```

Untracked (non-LOCKED) tracks report `"IN WEZ"` / `"OUT OF WEZ"` only.
`tti` is also exposed as `tgo` (time to go).

### Measured (smoke test)

- Head-on, LOCKED, in NEZ: pk 95%, tti 30.8 s, CBDR true, commit CLEARED.
- Beam aspect correctly identified; tail aspect correctly identified.
- 220 km target: OUT OF WEZ, limiting factor RANGE.
- Null track / NaN position / null spec → `null`. Degenerate geometry →
  finite values (pk 0.38, tti 1.4 s), never NaN.

---

## 6. Guidance — PN / APN (`pn()`), and the flyout loop

### The guidance law — `pn(mx, my, mvx, mvy, tx, ty, tvx, tvy, nP, gMax, tax, tay)`

Proportional navigation with an optional augmented (APN) term:

```
r  = target − missile,  r = |r|
vc = max(0.02, −(r · v_rel) / r)        closing rate (km/s)
los = (r × v_rel) / r²                  LOS rate (rad/s)
e_r = r / r                             LOS unit vector
e_l = (−ry, rx) / r                     LOS-perpendicular unit vector
aTperp = a_target · e_l                 target accel across the LOS
aLat = nP · vc · los + (nP/2) · aTperp  lateral accel command (km/s²)
a  = aLat · e_l,  clamped to aMax = gMax · 9.81 / 1000 km/s²
returns { ax, ay, vc, r, nCmd = a / 0.00981, losRate = los }
```

`nP` is the navigation constant (weapon `nPrime`, adapted per §5).
`tax, tay` is the target acceleration estimate — the APN term. With
`tax = tay = 0` this is plain PN.

### Aimpoint source (the #1 fix, 2026-12-06)

The missile steers on the **best available state estimate**, which depends
on the track type:

| Track type | Aimpoint | Why |
|---|---|---|
| `TRAINING` | **Raw** — `(t.x, t.y, t.vx, t.vy)`, the glide-smoothed exact state | The sim knows the exact state every frame. The g-h filter (≤ 2 Hz, 4 g accel cap) cannot keep up with a training track's hard weave (up to ~12 g), so steering on the filtered state aimed kilometres behind the target and the round overshot. Verified: filtered guidance missed a weaving training target by ~6 km and flew forever; raw guidance kills it (range 0.37 km → IMPACT). |
| `ADSB` | **Filtered** — `filterNow(t)`, dead-reckoned to now | Measurements are noisy (±0.3 km) and sparse (~10 s polls). The filtered state smooths the noise and dead-reckons between polls. Raw is the fallback only if the filter never initialised (`!fInit`). |

This is labelled in the telemetry as `guideSrc` (`RAW` / `FILTER` / `SPLASH` /
`DR`) and shown on the scope as `STEER: <src>·<mode>`.

### APN accel source and fallback

The APN term uses the **filtered** accel `(t.fax, t.fay)` — but only when it
is trustworthy:

```
use APN  if  track quality ≥ 0.35  AND  fAccelJump < 0.01 km/s²
else     →  plain PN, mode "PN·LOWQ" (low quality) or "PN·UNSTABLE" (accel jumping)
```

The fallback is logged once per round (`APN→PN FALLBACK`) and shown in the
telemetry (`guideMode`: `APN` / `PN·LOWQ` / `PN·UNSTABLE` / `PN`).
**Training tracks always use plain PN** — the filter's 4 g-capped accel
cannot track their weave, so the APN term would steer on a wrong accel.

### Missile flyout (per round)

Phases: `BOOST → MIDCOURSE → TERMINAL → IMPACT`.

- **BOOST** (`m.t < boostS`): accelerates toward `voBoost` (lofting weapons
  climb to 18° pitch). Then `MIDCOURSE`.
- **MIDCOURSE:** decays toward `vo·0.72`, loft bleeds off. At
  `range < termKm` → `TERMINAL` (link `PITBULL`).
- **TERMINAL:** accelerates toward `voBoost·0.92`. At `range < 0.38 km` →
  `IMPACT`.
- **IMPACT:** the round is resolved once (`m.resolved`): kill if
  `pk > 0.55` (target → `SPLASH`), else miss. The after-action PDF exports
  ~2.1 s after resolution, from a snapshot taken at launch. The console
  resets only when the **last** round resolves.

Per-frame, the missile integrates the PN/APN acceleration, renormalises
speed to the phase speed, and advances position by `mdt`.

### Measured (smoke test, simplified flyout model)

2 g sustained turn, filter updated every 0.5 s, filtered aimpoint:

| Law | Miss distance |
|---|---|
| PN | 0.078 km |
| APN (filtered accel) | **0.072 km** |
| APN (true accel — law check) | 0.091 km |

Known baseline from the live sim: APN 0.011 km vs PN 0.049 km on a 2 g turn.
The absolute numbers differ because the smoke-test model is simplified
(constant missile speed, no boost/drag phases); the ordering (APN < PN)
and the small absolute miss are what the test asserts.

Steady ADS-B-style target (10 s polls, ±0.3 km noise): APN/filtered miss
0.115 km, APN/raw 0.050 km, PN/raw 0.051 km — all well inside the 0.38 km
kill radius. The filtered position-error advantage itself is proven
directly by the filter test (§2: 0.145 km vs 0.263 km); the flyout miss
here is dominated by poll staleness for both aimpoints.

---

## 7. CPA vs own-ship — `cpaOwn(t)`

TCAS-style closest point of approach against the fixed own-ship origin:

```
relative position r = (t.x, t.y), relative velocity v = (t.vx, t.vy)
tCpa  = −(r·v) / |v|²          (seconds to CPA; clamped ≥ 0)
dCpa  = |r + v·tCpa|           (distance at CPA, converted to nm)
```

Alerts: **RA** if `dCpa < 2 nm`, **TA** if `dCpa < 5 nm`, when `tCpa < 180 s`.
Used by the threat score (§4) and shown in the CONTACT detail and the ADS-B
footer.

---

## 8. Pk calibration loop — `pkCal` (added 2026-12-06)

Every genuine engagement is logged and used to auto-tune the Pk model.

### Storage

`localStorage` key `mls-pk-cal-v1`: `{ records: [{ pk, hit }], mult }`, max
500 records (oldest dropped). Corrupt or missing data falls back to
defaults (`mult = 1`, empty records) with a visible **"UNCALIBRATED"** note.

### Recording

On each round resolution, `pkCal.record(pkLaunch, hit)` — **only for
genuine trials**: a forced miss (overshoot / timeout, §10) is a guidance
failure, not a Pk-model failure, and is **not** recorded. A round that
arrives after another round already killed the target is also not recorded
(it is not an independent trial).

### Auto-tune

Records are bucketed by launch Pk: `[0.05–0.3, 0.3–0.5, 0.5–0.68,
0.68–0.85, 0.85–0.97]`. For buckets with ≥ 5 samples:

```
bucket ratio = observed hit rate / predicted (bucket midpoint) Pk
global multiplier = mean of bucket ratios, clamped to [0.7, 1.3]
```

The multiplier moves at most **0.02 per record** (conservative — it cannot
swing wildly on a few engagements) and is **1.0 while fewer than 5 samples**
exist in any bucket (uncalibrated). It multiplies the Pk returned by
`intercept()` (§5), still clamped to `[0.05, 0.97]`.

### UI

A calibration panel in the SYSTEM panel (`<div id="pk-cal">`) shows the
multiplier, sample count, per-bucket predicted-vs-observed hit rate, and
"UNCALIBRATED" when fewer than 5 samples exist.

### Measured (smoke test)

- < 5 samples → mult exactly 1.0 (uncalibrated).
- 12 records (6 hits at pk 0.9, 6 misses at pk 0.3) → mult 1.071, inside
  `[0.7, 1.3]`, and it moves toward the observed rates.
- Corrupt storage (`"{not json"`) → defaults restored.
- Intercept applies the multiplier (pk 0.970 = raw 0.950 × mult 1.111).

**Honest limit:** the calibration is only as good as its data. It needs
real engagement outcomes accumulated over time; with no data it is exactly
the uncalibrated model. It tunes the *global* multiplier only — it does not
re-fit individual Pk factors.

---

## 9. Salvo logic (added 2026-12-06)

For a high-value shot, fire **two rounds** with a stagger instead of one.

### Qualification — `salvoQualifies(t, ic)`

```
threat ≥ 70
  OR  (pk < 0.8  AND  commit is CLEARED or MARGINAL)
```

Rationale: a high-threat target is worth two rounds; a marginal-Pk shot
(pk < 0.8 even when cleared) is worth a second chance. A high-Pk shot on a
low-threat target does not qualify — one round is enough.

### Mechanics

- SALVO is a toggle in the SYSTEM panel (`<input id="salvo">`), persisted
  in `localStorage` (`mls-salvo`).
- `fire()` → `launchRound()` per round. Round 1 launches immediately;
  if salvo is on, the shot qualifies, and the loadout has ≥ 2 rounds,
  round 2 is created `QUEUED` with a **4 s stagger** (`delayS = 4`), then
  boosts. Each round has its own id, round number, `pkLaunch`, resolved
  flag, and PDF snapshot.
- **Loadout is respected:** the loadout is decremented per round and the
  salvo never fires more than carried. If only 1 round remains, only 1
  fires.
- **Independent tracking:** each round flies its own guidance loop, has its
  own telemetry marker/trail/dashed line on the 2D scope and its own block
  in 3D, is logged separately (`FIRE R1` / `FIRE R2`), and resolves on its
  own outcome — round 2 still gets its own kill/miss decision after round 1
  misses. The missile badge shows `SALVO ×2` while two rounds fly, and the
  FSOL banner appends `· SALVO ×2` when the current solution qualifies.
- The console resets only when the **last** round resolves.

### Measured (smoke test)

- High-threat lock (TRN-01, threat ~73): 2 rounds, round 2 QUEUED with a
  4 s stagger, loadout 4 → 2, both logged, both resolve (514 steps).
- Salvo off: exactly 1 round, loadout −1, resolves cleanly (450 steps).
- Loadout never overdrawn.

---

## 10. Fallbacks for failures

Every failure mode in the targeting pipeline has an explicit fallback.
The governing rule: **a failure degrades the shot, it never blanks the
console and never produces NaN in the UI.**

| Failure | Fallback |
|---|---|
| Filter uninitialised | `filterNow` returns the raw track state; guidance uses it and labels the source `RAW`. Explicit and logged. |
| Filter divergence (residual > 3.0 km, > 2 prior updates) | Re-initialise from the latest measurement, increment `fResets`, log `FILTER RESET`. The diverged state never reaches guidance. |
| APN accel unreliable (quality < 0.35, or `fAccelJump ≥ 0.01`) | Plain PN automatically; one-time `APN→PN FALLBACK` log; `guideMode` shows `PN·LOWQ` / `PN·UNSTABLE` in the telemetry. Training tracks always use plain PN. |
| Target lost mid-flyout | Dead-reckon the last known point/velocity for **30 s max**, then declare `MISS — TARGET LOST` cleanly. The round never chases a phantom forever. |
| Missile overshoots the target | Tracked via `m.minRange`: if the range grows > 2.0 km past the closest approach (after getting within 5 km), declare `MISS — OVERSHOOT`. |
| Missile flies too long | `m.t > 180 s` of missile time → `MISS — TIMEOUT`. |
| Intercept solver: no solution / NaN / invalid inputs | Returns `null` (HOLD / NO SOLUTION). All displayed numbers are clamped to finite values (non-finite → 0, bad Pk → 0.5). |
| Pk calibration data missing / corrupt | Defaults (`mult = 1`), with a visible "UNCALIBRATED" note in the panel. |
| ADS-B feed down / empty | Training tracks are injected when the feed is `OFFLINE`/`DEGRADED`, the scope is empty, no missile is flying, and the last poll was > 60 s ago (`FEED DOWN — TRAINING FALLBACK`, logged). `ingest()` prunes them when the feed recovers. Status shows `DEGRADED`, no crash. |
| Exception inside the per-frame targeting update | `step()` (threat/quality/CPA loop and intercept, each per-track `try/catch`) and `loop()` (step/render each wrapped in `try/catch`) catch it, log a `STEP`/`RENDER` error, keep the last good solution on screen, and continue. A per-frame exception can never kill the console. |
| Corrupted track (NaN position/velocity) | The per-track `try/catch` keeps the last good values; the frame does not throw; the last good intercept is retained on screen. |
| PDF export fails | Wrapped in `try/catch` — a PDF failure is logged and never aborts the engagement resolution. |
| Forced miss recorded as Pk data | Excluded: overshoot/timeout rounds are not recorded for Pk calibration (§8), since they are guidance failures, not Pk-model failures. |

**Measured (smoke test):** lost target → MISS declared within the 30 s cap
+ 2.1 s (22.4 s elapsed, 447 steps); feed down → 6 training tracks
injected and logged; corrupted NaN track → no throw, last good solution
kept; all intercept guards return `null` or finite values.

---

## 11. Weapon table and loadout

| Weapon | Avg speed Vo | Boost | rMax | rNez | rMin | nPrime | gMax | Notes |
|---|---|---|---|---|---|---|---|---|
| AIM-9X | 0.72 km/s | 0.98 | 22 km | 12 km | 0.7 km | 4.6 | 38 g | IR-only, no loft, terminal 6 km |
| AIM-120D | 1.05 km/s | 1.38 | 160 km | 55 km | 3.5 km | 3.6 | 32 g | Loft, terminal 14 km |
| AIM-260 | 1.28 km/s | 1.62 | 200 km | 80 km | 5 km | 4.1 | 36 g | Loft, terminal 16 km |

Default loadout: AIM-120D ×4, AIM-9X ×2, AIM-260 ×3. `accel` (boost
acceleration) and `boostS` (boost duration) per weapon are in the table in
code (`WPN`). All values are sim values.

---

## 12. What the smoke test covers

`test-targeting.cjs` (Node, no dependencies beyond the standard library)
loads the **real** `index.html` script in a `vm` context with stubbed DOM,
then runs 12 groups, 63 assertions:

1. Filter — steady target (position/velocity/gains/quality).
2. Filter — 2 g maneuver (bounded error, accel estimate, gain scheduling).
3. Filter — noisy ADS-B polls (filtered < raw error, quality usable).
4. Filter — divergence reset (re-init, logged, re-acquired).
5. Intercept — head-on / beam / tail / far (aspect, CBDR, commit, WEZ,
   limiting factor, finite numbers).
6. Intercept — NaN / null guards.
7. Guidance — PN vs APN on a 2 g turn (filtered aimpoint).
8. Guidance — filtered vs raw on steady ADS-B traffic.
9. Threat — quality weighting, CPA urgency, 0–100 scale, breakdown fields.
10. Salvo — two rounds, QUEUED stagger, loadout, independent logging,
    both resolve; single shot when off.
11. Fallbacks — lost target (30 s cap), feed down (training fallback),
    corrupted track (no throw, last good kept).
12. Pk calibration — uncalibrated, bucket stats, multiplier bounds and
    movement, corrupt-storage fallback, intercept applies the multiplier.

Run it: `node test-targeting.cjs` (exit 0 = all pass).

**Result at deploy: 63 passed, 0 failed.**

---

## 13. Honest limits — what this is not

- **Pk is a model, not a validated probability.** The factors (0.95 base,
  range/aspect/maneuver/time/jam/SNR) are reasonable sim values, and the
  calibration loop (§8) tunes them toward observed outcomes — but it needs
  real engagement data accumulated over time, and it only tunes a single
  global multiplier. Do not treat a displayed Pk as a measured kill
  probability.
- **The missile flight model is simplified.** Constant average speed per
  phase, no drag, no motor burn profile beyond the boost timer, no seeker
  field-of-view or gimbal limits, no countermeasure modelling beyond the
  jam/SNR Pk factors and a flarePk penalty. The weapon ranges and speeds
  are sim values.
- **Own-ship is a fixed reference point.** No own-ship motion, no
  own-ship maneuvering, no launch-platform kinematics.
- **The filter is alpha-beta-gamma, not a Kalman filter.** It has no
  covariance, no measurement-noise model, and the accel cap (4 g) means it
  cannot track hard maneuvers — which is why training tracks use the raw
  aimpoint (§6). An IMM (interacting multiple model) was considered and not
  implemented; the adaptive g-h gains were judged sufficient for ADS-B
  traffic, which is the filter's actual job.
- **ADS-B data is opportunistic.** The free upstreams frequently fail from
  Cloudflare egress; the feed then runs off the KV cache (up to 15 min
  stale) or goes DEGRADED with training-track fallback. Track quality and
  the CPA/threat weighting degrade gracefully, but a stale feed is a stale
  feed.
- **The guidance smoke-test numbers are from a simplified model**
  (constant missile speed, no boost/drag). The live-sim baseline is APN
  0.011 km vs PN 0.049 km on a 2 g turn; the smoke test reproduces the
  ordering, not the exact numbers.

---

## 14. Files in this ZIP

| File | What it is |
|---|---|
| `index.html` | The whole console — all targeting code, UI, 2D/3D radar, ADS-B ingest, missile sim, PDF export. ~133 KB, single file. |
| `worker-template.js` | Cloudflare Worker template that serves `index.html` and proxies ADS-B (`/api/adsb`) with a KV cache. |
| `deploy-fire.py` | Deploy script. `python3 deploy-fire.py put` uploads the worker (the `assets` step is not used — the UI is inlined in the worker). Pops a Cloudflare approval card; verify live after deploy with `curl https://fire.xyqen.com/`. |
| `ALGORITHMS.md` | This document. |
| `test-targeting.cjs` | The 63-assertion Node smoke test (not shipped in the worker; included for reference). |

No credentials, keys, or passwords are in this ZIP. The deploy script reads
Cloudflare credentials from the environment / approved flow, never from a
file in the archive.
