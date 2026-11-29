# Handoff: AMB inside the WBIC + MPC trot

Written 2026-11-26 and brought up to date on 2026-11-27, at the end of the session that put the trot on
whole-body impulse control (Kim et al. 2019). Nothing of AMB is in the trot yet. This file is the starting
point for that work.

## Status after the third session (2026-11-28, branch `amb-trot`; this session's work uncommitted)

Steps 0 to 2 of the agreed order are done. Report: `reports/trot_amb/REPORT.pdf`, rebuilt by
`/home/ege/legged/iros/.venv/bin/python figs/trot_amb/run_experiments.py` (about 100 runs, 6 min; `--only`,
`--out`). Tests: `ctest` 22/22. With the new keys at their defaults the trot (both paths) and key-B `MdlAMB`
log the same values tick for tick as before. The rest of this file is the state before that session; where
the two disagree, this section and the report are newer.

What exists now (all `[trot]` keys, defaults leave the trot unchanged):

- `amb`, `amb_mode = "offset" | "passthrough"`: `TrotAMB` (`TrotAMB.{hh,cc}`) runs `MdlAMB::ambLaw` on the
  current stance pair in every two-foot phase. `MdlAMB::geometry/robotMomentum/project` take a `pair_t`; the
  second diagonal is ordered **RL to FR** (mirror image, proven in `test_trot_amb`).
- `swing_lift_time`: the swing rises in a fixed time, holds, comes down in the same time.
- `amb_centre`: the base position task takes its horizontal error from the planted feet, not from the
  position estimate. Across the support line it keeps the CoM the robot would have with its swing feet on
  their planned references over the line; along the line it follows the commanded velocity's component along
  it (also the MPC's velocity reference). The feet that lift get touchdown points whose line passes under the
  CoM (`SwingTrajectory::shiftEnd`). A commanded velocity therefore gives a zig-zag along the two diagonals.
  Ege, 2026-11-27: the centring is fine for now, to be fixed later.

Measured, in place, ground truth unless stated:

- **AMB with centring gives a slow trot in place**: two-foot phases of 0.75 to 2.0 s, four-foot phases of 0.2
  to 0.5 s, every phase a real two-foot stand, roll and pitch within 1.5 deg, both modes.
- **A centred robot stays on a diagonal**: one 30 s two-foot phase after 2 s on four feet is held within
  0.7 deg in offset mode, the legs settled at 16 deg. The pass-through's legs creep outward (about 5 deg/s)
  and it falls after 12.7 s.
- **Without AMB no phase of any slow gait is a two-foot stand.** The body tips about 15 deg onto a swing
  foot, or falls. The baseline table below ("How long a two-foot phase survives") measured three-foot
  phases: the old swing profile leaves the ground too slowly (0.7 mm after 0.4 s of an 8 s swing).
- **The swing legs absorb a CoM start within about 3 mm of the line** (held at -3.1 to +2.7 mm, lost at 5.5
  and -6.0 mm). The default footprint has the CoM 9 mm off each diagonal at the first lift-off, hence the
  centring. Centring alone holds nothing; AMB alone falls after 2.5 s.
- Pass-through needs joint friction cancelled (`amb_joint_friction`), as `MdlAMB` did; the offset mode does not.
- The attitude integral does not disturb AMB (off: same or slightly smoother).
- Filters in the loop: at 1.0 s two-foot phases both filters are tolerated (rms three to five times the
  ground-truth value); with the position/velocity filter 2.0 s phases run 60 s. A 30 s hold fails with that
  filter, with or without AMB: its estimate sinks 2 cm and slides several centimetres while the robot stands
  on four feet in a gait that slow.
- Limits: a 0.1 s lateral push mid-phase is survived up to 20 / 50 N (offset) and 10 / 20 N (pass-through);
  a stop key during a long two-foot phase can fall.

Step 3, first part (slow forward, done 2026-11-27): at 1.0 s two-foot and 0.5 s four-foot phases a
commanded 0.02 to 0.15 m/s gives 0.016 to 0.099 m/s with every two-foot phase held (roll and pitch within 5 deg);
0.20 m/s falls; both filters in the loop are tolerated at 0.10 m/s; lateral and yaw commands work. Without the
law the same zig-zag tips onto a swing foot in almost every phase; with nothing it falls. The pass-through
fails forward. Report Sec. 6.

Step 3, second part (open): AMB at the normal 0.3 s gait. As built it never acts there (`amb_min_swing`, and
the 0.15 s swing is shorter than lift, return and descent together): logs with `amb = true` equal `amb = false`.
It needs a form of the law that acts on the deviation of L from the gait's own profile.
Measured first (2026-11-27, law observing only, scratch runs, not in `results.json`), 0.3 s gait, ground truth:

| | 0.35 m/s | 0.70 m/s |
|---|---|---|
| L about the stance line over a stance | -0.94 to -0.84 kg m^2/s | -1.89 to -1.68 |
| CoM offset from the line over a stance | +15.7 to -12.6 mm | +30.0 to -26.7 mm |
| cycle-to-cycle sd of L, steady | 0.0004 | 0.0008 |
| roll / pitch rms, steady | 0.04 / 0.05 deg | 0.09 / 0.14 deg |
| L deviation after an 80 N, 0.1 s lateral push | 1.4, then up to 2.8, gone after 3 to 4 stances | 1.3, up to 3.1 |

In steady state there is no deviation to act on at the 0.3 s gait. After a push the deviation is 1.4 to 3
kg m^2/s, well beyond what the swing legs change in one stance.

Ege, 2026-11-27: the gait may be retuned, it need not be the 0.3 s one. Done since (scratch runs, not in
`results.json`), plain forward trot, default swing profile, 8 mm depth, ground truth:

| two-foot phase | 0.10 m/s | 0.20 m/s | 0.35 m/s | 0.50 m/s |
|---|---|---|---|---|
| 0.2 s | roll/pitch rms 0.06/0.04 deg | 0.11/0.08 | 0.18/0.16 | 0.26/0.24 |
| 0.3 s | 0.21/0.15 | 0.39/0.29 | 0.66/0.51 | 0.93/0.73 |
| 0.4 s | 0.61/0.52 | 1.11/0.91 | 1.86/1.37 | 3.10/1.94 |
| 0.5 s | 1.21/0.95 | 2.82/1.81 | falls | falls |
| 0.6, 0.7 s | falls | falls | falls | falls |

With `swing_lift_time = 0.1` it is worse (0.4 s falls from 0.2 m/s, 0.5 s and up fall everywhere). The CoM's
deviation from the intended crossing (CoM passes the line at mid-phase at the commanded speed) at the start
of a phase scatters by 1.1 mm at 0.2 s, 2.5 mm at 0.3 s, 2 to 8 mm at 0.4 s, 4 to 10 mm at 0.5 s, and grows
two- to threefold within the phase.

`amb_dynamic = true` (built, default off): the law is fed the deviation of L and c_h from that intended
crossing. **Result: worse than the plain trot.** At 0.3 s it adds a little rocking (0.28/0.24 against
0.21/0.15 deg at 0.10 m/s) with the legs at their bound in every phase; at 0.4 s and above it falls where the
plain trot does not. Two versions: with no return before landing every case fell within 2 s (the law swings
the legs away from the side the body leans to, so a foot landed there stands on the wrong side); with the
return it is as above. The deviations are larger than the swing legs' 3 mm, as in the static case before
the centring existed.

What the numbers suggest instead (my analysis, not built): the plain trot holds the CoM's velocity across
the line constant. With two point feet L_dot = M g c_h regardless, so the momentum that builds up while the
CoM is off the line has to go into body rotation, and that grows with the cube of the phase. A crossing in
which the CoM slows towards the line and speeds up away from it, c_h(t) proportional to sinh((t - T/2)/tau)
with tau = sqrt(h/g) = 0.17 s, needs no body rotation at all. It asks for the landing line at
tau tanh(T/(2 tau)) v ahead of the CoM, where the footstep law puts it at v T/2: the same at 0.15 s, 40 %
too far at 0.4 s, 62 % at 0.5 s. A gait built on that crossing would leave AMB the small residual it can
handle.

### Third session (2026-11-28): the Y key and the natural crossing

**Profiles and the Y key (Ege's wish: the slow gait on its own key, not a second module class).**
`MdlTrot::setProfile(section)` selects the settings of the next activation: `""` is `[trot]`, any other
name is that section laid over `[trot]` key by key. `Y` starts the trot on `[slowtrot]`
(`config/default/slowtrot.toml`: 1.0 s two-foot, 0.5 s four-foot, whole-body, fast lift, AMB offset mode,
centring, in place); `T` is `[trot]` as before. One module, one set of log names; the settings are re-read
in `activate()` only when the profile changed. Checked: `Y` equals the same gait set through `trot.*`
overrides tick for tick (28 944 ticks, 0 difference); `T` after `Y` in one session trots at 0.7 m/s on
`[trot]`; the four defaults-off reference runs are identical to the pre-change ones. A `-c "trot.x = ..."`
override does not reach a key `[slowtrot]` sets: override `slowtrot.x`.

**Natural crossing (`[trot] natural_crossing`, default off) works, and it is a change to the gait, not to
AMB.** Velocity reference of the MPC, the body reference and the position task: the pendulum's crossing of
the stance line (`_referenceVelocity`), entry velocity raised so the cycle mean is the command
(`_crossingEntryVelocity`). Foot placement: lead across the landing pair's own line cut to
(v / w) tanh(w T / 2) (`_startSwing`). Roll / pitch rms [deg], ground truth, AMB off, 15 s, one run each:

| two-foot | 0.10 m/s | 0.20 m/s | 0.35 m/s | 0.50 m/s |
|---|---|---|---|---|
| 0.3 s, constant | 0.21 / 0.15 | 0.39 / 0.29 | 0.66 / 0.51 | 0.93 / 0.73 |
| 0.3 s, natural | 0.10 / 0.05 | 0.13 / 0.09 | 0.17 / 0.12 | 0.21 / 0.17 |
| 0.4 s, constant | 0.61 / 0.52 | 1.11 / 0.91 | 1.86 / 1.37 | 3.10 / 1.94 |
| 0.4 s, natural | 0.27 / 0.25 | 0.32 / 0.33 | 0.39 / 0.41 | 0.41 / 0.42 |
| 0.5 s, constant | 1.21 / 0.95 | 2.82 / 1.81 | falls | falls |
| 0.5 s, natural | 0.48 / 0.47 | 0.65 / 0.64 | falls | falls |
| 0.6, 0.7 s, both | falls | falls | falls | falls |

Achieved speed equals the command to 1 mm/s. No change at the default gait (two-foot 0.15 s, 0.35 to
1.0 m/s); 0.2 s at 0.7 m/s 0.14 / 0.15 against 0.35 / 0.33. With both estimators in the loop: 0.4 s at
0.35 m/s 0.51 / 0.69 against 1.84 / 1.23. At each phase start the CoM is where the crossing needs it: sd
0.3 to 2.9 mm at 0.4 s (constant: 0.9 to 7.8 mm), growing to 2 to 5 mm by the end of the phase.

**AMB on top of it (`amb_dynamic`, nominal now the natural crossing): still not a gain.** Same as off at
0.3 s (legs swing 13 to 19 deg), more rocking at 0.4 s (0.54 against 0.39 deg at 0.35 m/s, a fall at
0.5 m/s, legs 35 to 52 deg), falls at 0.5 s where the trot without it holds 0.1 and 0.2 m/s. AMB now stays
off until the command has ramped in: a share of the authority did not bound it (37 deg of leg swing at 0.2
of the authority on the 7 mm start-up deviation, fall within 2.3 s). Why it cannot trim here (my reading):
the law's time constant is 0.28 s and the legs must be back within the same 0.3 to 0.5 s phase, so what
they take from the body they give back before landing; and a leg swung as a counterweight moves the foot
away from the side a recovery step would go to.

**Tried and removed: re-aiming the landing feet during the swing** from the predicted touchdown velocity
(pendulum across the stance line, gain / w on the excess over the entry velocity). Worse at every gain
(0.25, 0.5, 1.0): 0.4 s at 0.5 m/s 0.53, 0.63, 1.83 deg roll rms against 0.41.

**Where the long phases fail (one scratch run each, `startup.py`):** the falls at 0.6 and 0.7 s happen 2 to
4 s in, at the start. The stand's footprint has the CoM 9.4 mm off the first diagonal; with the footprint
moved 15 mm back (`trot.origin` x = -0.015, first lift-off at -1.7 mm) 0.6 and 0.7 s survive 15 s at 0 and
0.1 m/s, rocking 1.6 to 7 deg rms. 0.35 m/s still falls at 0.5 s and above.

**State of the regimes.** Two-foot up to 0.4 s: natural crossing, no AMB. From 0.75 s: `Y` (centring, AMB;
in place, forward zig-zag at 0.75 to 1.0 s). 0.5 to 0.7 s: neither works; the open piece is the start-up
(body over the first diagonal before the first lift-off) and then whether the crossing or the centring
carries that range. Not in the report or the harness yet: everything of this session is from scratch runs
(`fmap.py`, `crossing2.py`, `natcheck.py`, `startup.py`, `profile_check.py`).

### Capability analysis (2026-11-29, `latex/amb_capability.tex` + `.pdf`, figure from `latex/make_figure.py`)

Written for Ege's advisor: what AMB can balance, derived and compared with measurement and the thesis.
Model: L = M h c_dot - I_e alpha_dot (alpha: common swing of the free legs), which makes the robot an
inverted pendulum on a support point movable by +-J alpha_max, J = I_e / (M h). From the MuJoCo model at the
trot posture I_e = 0.055 kg m^2, J = 13.1 mm/rad, h = 0.276 m, omega = 5.97 1/s, diagonals at 40 deg. Bounds
at alpha_max = 0.9 rad: 11.8 mm of rest offset, 0.295 kg m^2/s of momentum. The law (third order in L) leaves
the legs at alpha_f = -p_f / J, p_f = (1 + k2 w^2 / k0) c0 + (w^2 + k1) L0 / (k0 M h): 11.1 deg per mm of
start offset (measured 11.0 / 13.2), range 4.7 mm (measured: held +4.1 / -5.3, lost +4.8 / -6.0), legs at
their bound from 0.12 kg m^2/s. Pushes on the 8 s static hold: held at 0.19-0.20 (10 N x 0.1 s lateral), lost
at 0.23 (12 N); thesis 0.273 held, key-B port 0.24. Corrections to earlier statements of mine: the static
range is 4 to 5 mm, not 3 (the older basin runs also counted a fall after the phase); the law's dominant
time constant with the trot's gains (950, 360, 41) is 0.18 s, 0.28 s is for the thesis' Table 6.2 gains.
Scratch: `capab.py`, `capab2.py`, `legauth.py` (data in `capab.json`, `capab_b.json`, `legauth.json`).

Running: simulations no longer exclude each other. `-c "logserver.server_port = N"` gives each its own port
(two at once log the same values as either alone); the harness uses 5510 and up, six runs at a time, and
leaves the default 5500 to an interactive `bin/sim.sh`.

## The research question (Ege, 2026-11-26)

AMB keeps the robot balanced on a diagonal pair of feet. Two questions follow:

1. Can that be used for **slow trotting**, meaning a trot whose two-foot (diagonal) support phases are long?
   Ege's idea: with AMB the two-foot phase can be prolonged, and that is useful.
2. Does AMB help at **fast trotting**?

**Terminology (Ege confirmed, 2026-11-26): "double support" is the two-foot diagonal phase.** Slow trotting
means long two-foot phases. In `MdlTrot` the timing is

- two-foot (diagonal) phase = `(1 − duty) · period` = the swing time of the other pair,
- four-foot phase = `(duty − 0.5) · period`,
- below duty 0.5 there is no four-foot phase but a flight phase of `(0.5 − duty) · period`, and the two-foot
  phase is `duty · period`.

At a fixed period a higher duty factor shortens the two-foot phase and adds four-foot overlap, so a longer
two-foot phase needs a longer swing time, not only a higher duty factor. Parametrise the gait by the two
durations, not by period and duty: `period = 2 (t_two + t_four)`, `duty = 1 − t_two / period`.

## Where things are

- Repo `/home/ege/legged/iros/project`, branch `amb`, in step with `origin/amb`. Three commits hold this work:
  `99655d6` "wbic+mpc implementation done", `885dc7a` "flight phase handled in wbc", `47e1f48` "attitude integral
  added". Ege commits; Claude only when asked.
- `[trot] wbc = true` selects the whole-body trot. Default is `false`: key T runs the old per-leg trot.
- Results: `reports/trot_wbc/REPORT.pdf` (10 pages), rebuilt by
  `/home/ege/legged/iros/.venv/bin/python figs/trot_wbc/run_experiments.py` (189 runs, 20 min; `--only`, `--out`).
- Tests: `cd build && ctest` gives 21/21.
- Plan of this session: `/home/ege/.claude/plans/i-want-to-investigate-hazy-hammock.md`.
  Earlier handoff (still valid for the AMB side): `/home/ege/legged/iros/docs/HANDOFF_trot_wbc_amb.md`.
- Thesis as markdown: `/home/ege/legged/quadcontrol-amb/paper/*.md` (Ch. 6 is `06-wbc-integration.md`).

## What the whole-body trot is

| Piece | Where | Notes |
|---|---|---|
| Task assembly + solve | `MdlTrot::wbcSolve` (static, testable) | contacts > body orientation > base position > one task per swing foot; gains 100/10 |
| Per-tick glue | `MdlTrot::_wbcTick` | state from the two estimator modules, MPC first-step forces as `f_des`, joint command τ + PD 30/3 on every leg |
| Seam in the old code | `MdlTrot::_trotDuring`: `if (_wbc && _wbcTick()) return;` | gait clock, footstep law, swing quintic, body reference, MPC call are shared with the old path |
| Solver, model | `QuadrupedWBC`, `QuadrupedDynamics` | `MAX_TASKS = 6`: two body tasks and up to four swing feet; a problem with no contact (flight) is solved, the base then falls freely |
| Touchdown height | `_startSwing`: `wbc_touchdown_depth` below the foot's lift-off height | old path keeps the nominal footprint height |
| Log | `MdlTrot_wbc` (47 doubles, layout at `_logWbc` in `MdlTrot.hh`) | desired and solved forces, QP status, task errors, swing errors, tick time, the MPC's roll and pitch reference |
| Attitude integral | `_trotDuring`, before the body reference is integrated | `_attitudeComp` enters `_solveMPC` as the reference roll and pitch |

Decisions Ege took (2026-11-26 and 27):

- **Torque is capped, never an error.** The 20-tick saturation abort was removed from both trot paths and
  `torque_saturation_limit` no longer exists.
- **Pitch offset**: first documented, not fixed (2026-11-26); on 2026-11-27 Ege had the **attitude integral**
  added (`wbc_attitude_integral_gain = 0.5`, whole-body path only, on by default). Once per gait cycle half of
  that cycle's mean roll and pitch is moved into the MPC's roll/pitch reference, as Kim's released code does
  continuously (`rpy_int`, `rpy_comp`). It holds the mean tilt within about 0.01° at every speed, cadence and
  duty tested. `wbc_attitude_integral_input` (0.01 rad) is its anti-wind-up for pushes. Report Sec. 3.2.
  For any study of the uncompensated controller set the gain to 0 (the harness' `KI_OFF`).
- **Touchdown fixed** for the whole-body path (feet land 1–5 ms early at ≤ 0.14 m/s instead of 21–26 ms early).
- **Flight phases are handled by the whole-body path** (Ege, 2026-11-27). Before, any duty below 0.5 ended in a
  module ERROR at the first flight phase. Report Sec. 3.7 has the duty sweep (harness experiment `duty`, 0.30 to
  0.70 at the 0.3 s period): all runs complete; with flight the whole-body trot pitches nose-up (−1.2° at duty
  0.30, 0.35 m/s; positive pitch is nose down), rides up to 12 mm low and is airborne at most about half the
  scheduled time. Cause found for part of it: the legs (8.3 of 15.2 kg, all knees one way) carry pitch angular
  momentum at push-off that the rigid-body MPC does not see; in flight it moves to the trunk. Sec. 3.7 has the
  numbers and what is still unexplained. The attitude integral now removes the mean; the moments behind it
  remain and show as the MPC's pitch reference (about +2° at duty 0.30).

## Rules for the next session

- **Judge a controller on full ground truth.** `orientationestimator.use_ground_truth` is `true` by default but
  `posvelestimator.use_ground_truth` is `false`. The harness sets both to `true` on every run and keeps two
  filter-in-the-loop runs as a separate comparison. Say which state input every number used.
- One `simulation` process at a time. Headless runs need `< /dev/null`. Always pass
  `supervisor.log.file_name` (`bin/localconf.toml` enables logging into `bin/deneme.mat`).
- Compare logs aligned on the control tick; the log thread starts and stops on wall-clock-dependent ticks.
- A log line holds 127 doubles: `MdlTrot_wbc` does not fit next to the full default variable list.
- **AMB and the attitude integral both act on roll.** The integral moves the MPC's roll reference once per
  cycle on the cycle-mean roll; an AMB term would act within the two-foot phase. Decide early whether the
  integral stays on in AMB runs (it removes a mean, not the rocking) and say so with every result.
- The viewer's red marker and trail are the shadow filter's estimate, drawn on purpose even in ground-truth
  mode; the controller gets truth (checked).

## Measured baselines without AMB

All on ground-truth state, in place unless stated. Report Sec. 4 has the tables.

**How long a two-foot phase survives** (15 s of trot, `wbc_touchdown_depth = 0.008`, one run each, scratch
runs of 2026-11-26, not in `results.json`; measured **before the attitude integral existed**, so step 0 below
has to repeat them with the integral on, its default, before any AMB comparison):

| Two-foot phase | Four-foot phase | Whole-body trot | Old path |
|---|---|---|---|
| 0.50 s | 0 | no fall, roll and pitch within 1.1° | no fall, within 0.7° |
| 0.75 s | 0 | falls 3.0 s after trot entry | falls after 7.9 s |
| 1.0 s | 0 | falls after 7.2 s | falls after 5.7 s |
| 1.5 s | 0 | falls after 12.7 s | falls after 6.3 s |
| 2.0 s | 0 | falls after 14.9 s | falls after 6.3 s |
| 0.50 s | 0.2 s | no fall, peak roll 5°, pitch 4° | not run |
| 1.0 s | 0.2 s | no fall, peak roll 21°, pitch 19° | not run |
| 1.5 s | 0.2 s | no fall, peak roll 17°, pitch 15° | not run |

So without AMB the limit lies between 0.50 and 0.75 s of two-foot support, and a 0.2 s four-foot phase rescues
longer ones only by catching a body that has already tipped 15–20°. This is the regime where AMB can show an
effect. Reproduce with the harness' `overrides()` plus `trot.duty`, `trot.period`, `trot.wbc_touchdown_depth`.

**Other baselines** (report Sec. 4):

- Momentum L about the stance diagonal, in place at the 0.3 s gait: peak 0.011–0.042 kg m²/s, CoM within 3 mm
  of the line. At 0.70 m/s: peak 1.82–1.87 kg m²/s every stance and the CoM sweeps 53–58 mm across the line.
  That large value belongs to the gait: the body moves forward over a diagonal that is oblique to the motion.
- dL/dt = M g c_h holds on two-foot stance (correlation 0.99; slope 0.90–0.96 about the line frozen at stance start).
- Lateral 0.1 s push, in place, 0.3 s gait: recovers from 180–200 N (whole-body) and 140–160 N (old path). The
  boundary is not clean: one case fails at 170 N between successes at 160 and 180–185 N.
- Static diagonal balance (earlier work, centreline posture): without AMB the robot falls 1.2 s after lift-off;
  with AMB it balances and recovers 9–12 N pushes.
- **Touchdown depth depends on swing time.** 3 mm suits the 0.3 s gait; at a 1.0 s period roll rms is 1.40° with
  3 mm and 0.22° with 8 mm. Fix this parameter before comparing anything at slow cadence.

## Three facts that shape the design

1. **No free rows.** A trot stance uses all 18 degrees of freedom (contacts, body orientation, body position,
   swing feet). A new lowest-priority task does nothing. AMB has to take over or add to an existing row, or act
   outside the hierarchy (MPC forces, foothold).
2. **L about the stance line is not an acceleration-level task.** With two point feet dL/dt = M g c_h whatever
   the joint accelerations are, and the QP's floating-base rows enforce that. AMB works one level up, through
   where the CoM goes relative to the line.
3. **Time scale.** With the thesis gains the AMB law's dominant time constant is about 0.28 s (my calculation).
   A 0.15 s stance is shorter than that; a 0.75 s stance is not.

## The seam: the swing foot's tangential direction

Thesis Ch. 6 splits each swing foot's task into three directions measured from its hip, relative to the stance
line: normal (along the line), radial (hip to foot, the leg length), tangential (perpendicular to both: the way
the foot moves when the leg swings about an axis parallel to the line). AMB commands only the tangential one,
as a foot acceleration `ρ θ̈ e_t`, and passes the measured tangential position and velocity through as
references so no PD fights it; normal and radial stay under ordinary PD. Code: `MdlAMB::principalFrame`,
`tangentialArc`, `swingReference`, `tangentialFeedforward` (public statics, not tied to a leg pair).

In the trot the swing feet already have their two rows, so AMB needs no new task: it changes what the swing
tasks ask for along the tangential direction. The conflict is the stride: with the leg hanging down the
tangential direction is horizontal and perpendicular to the diagonal, which lies about 37° from the forward
axis, so about 60 % of a forward step is tangential. In place there is no stride and AMB can own that direction
for most of the swing; moving forward it can only be an addition to the swing trajectory.

## What `MdlAMB` assumes that a trot breaks

- Fixed pair: FL and RR stance, FR and RL swing (`geometry`, `project`, `robotMomentum` use legs {0, 3}).
- Stance feet on the body centreline, reached through `MdlDiagonalStance`. Gains (950, 360, 41) and template
  masses were tuned there, where the tangential direction is pure hip abduction with 4–7 mm of CoM authority.
  On the trot's nominal footprint the geometry and the authority are different and unmeasured.
- Body orientation gains 400/40 were needed there (100/10 let the symmetric swing mode run away); the trot uses 100/10.
- Base state from the two planted feet; the trot uses the estimator modules instead, which is what should stay.
- The law has state (third order in L). L changes sign when the stance diagonal changes, because the line's
  direction does. What the state does at a pair switch is undecided.

## Agreed order (Ege confirmed it on 2026-11-26)

Ege's summary: first test whether AMB holds a trot diagonal stance, without centring the legs; then assess
whether it improves the trot gait at different speeds, trot in place included.

0. Housekeeping before any comparison: add the two-foot-phase sweep to `figs/trot_wbc/run_experiments.py` with
   the gait parametrised by `t_two`, `t_four`, and settle the touchdown depth for slow gaits.
1. **Static check on the trot's own footprint**: from a normal stand lift one diagonal pair and balance with AMB
   on the other, both pairs, no centreline stepping. If AMB cannot hold this, it cannot help a trot.
2. **Trot in place** with long two-foot phases and a short four-foot phase: AMB on the tangential direction
   during the two-foot phase, fading out before touchdown so the foot lands on its target; the four-foot phase
   is where the law's state is handed over or reset. Compare against the table above: longest two-foot phase
   without a fall, peak roll and pitch at 1.0 and 1.5 s, push limit.
3. **Forward at several speeds** (the report's 0.35, 0.70, 1.00 m/s are the baseline): AMB as an addition to the
   swing trajectory, regulating the deviation of L from the gait's own profile, not L itself. Include the
   normal 0.3 s gait, where little effect is expected but the measurement is cheap.
4. Every comparison is AMB on against AMB off on the same gait, on ground-truth state, with the filter runs
   as a separate row.

Comparisons worth keeping in view, neither of which is the thesis' AMB: acting through the MPC's horizontal
forces, and through the foothold.

## Open items carried over

- Why a 9–11 mm position lag remains on ground truth at speed (it drives the pitch offset the attitude integral
  now covers).
- Uncapped torque requests reach hundreds of times the limit in recovered pushes near the boundary (roll above
  27°); the cap makes it harmless, the cause is not examined.
- After a module ERROR the Supervisor's sit can roll the robot over.
- `test_trot_wbc` does not check the body tasks' error signs.
- With both filters in the loop the whole-body trot keeps less of its advantage over the old path (roll rms
  0.29° against 0.50°, pitch rms 0.33° against 0.41°), the true pitch keeps the attitude filter's bias (+0.11°,
  the integral zeroes the estimated tilt), and the attitude filter drifts 1.5° in yaw over 12 s.
- Other gaits run by changing `trot.phase_offset` alone (bound, pace, pronk; check runs of 2026-11-27, not in
  the harness): no falls at duty 0.5, bounding rough (pitch rms 3–5°). Hard limit: a flight phase longer than
  the MPC horizon (`mpc.horizon × mpc.dt` = 0.15 s) leaves solves with no contact in the horizon and the trot
  ends in a module ERROR (pronk at duty 0.4).
- Flight gaits ride up to 12 mm low and are airborne at most about half the scheduled time; not explained.
