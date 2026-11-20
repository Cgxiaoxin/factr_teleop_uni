# Design: Action Chunk Time Interpolation (30 Hz → 125 Hz)

Date: 2026-11-20  
Status: approved for implementation planning (2026-11-20)
Notes: Path B stays ZOH pending user bench; max_delta semantics documented in §9.2  
Scope: `wbc_robot_bridge` + `hitl_dagger` absolute policy path only

## 1. Problem

Policy action chunks live on a 30 Hz time axis (`ACTION_HZ`, `dt=1/30`). Today:

1. Arbiter (`ChunkPlayer`) samples by time but with **ZOH** (hold whole step).
2. It publishes ~30 Hz single poses.
3. `wbc_robot_bridge` stores the latest pose in `_pending` and **re-sends it at 125 Hz** (another ZOH).

Result after WBC lowpass (`α=0.2`): velocity ripple at 30 Hz (~±40% in sim), extra lag. Linear interpolation of the known chunk removes the stair-step before lowpass.

Gripper path is **out of scope** (bridge event → `set_closed`; WBC ~20 Hz I/O is unrelated).

## 2. Goals

1. Velocity semantics stay on the 30 Hz axis: `v ≈ Δq / dt` (`dt` from chunk; do not redefine step size).
2. Hold `(chunk, t0, hz|dt)` at the layer closest to WBC (`wbc_robot_bridge`); sample with real monotonic time → continuous `q_ref(now)`.
3. Sampling rate-independent: same `q(t)` whether called at 125 Hz or 20 Hz.
4. No extra delay beyond what the chunk already encodes (full horizon known).
5. Align absolute topic/space with docs (`/follower/*/command_absolute`, follower-space).
6. Do not change gripper path, WBC lowpass/OTG params, or unrelated code.

## 3. Non-goals

- Changing WBC `lowpass_alpha`, OTG, or `execution_rate_hz`.
- Gripper open/close timing or continuous gripper trajectory resampling.
- Soft blend (50–100 ms) on chunk switch in v1 (defer; rely on TrackingOTG).
- Raising policy publish rate as a substitute for bridge interpolation.

## 4. Decisions (locked)

| Topic | Decision |
|-------|----------|
| Where to interpolate | **Bridge** at 125 Hz `_tick` |
| Arbiter role | Keep arbitration; **forward chunk + t0**, stop being the 30 Hz stair-step source for joints |
| Absolute topic/space | **Follow docs**: follower-space → `/follower/{side}/command_absolute` (or chunk topic consumed by bridge). Fix code that still publishes `/leader/*/command_abs` + inverse map |
| Chunk discontinuity | **v1: OTG absorbs**; no bridge blend |
| Exhausted chunk | Hold last knot; keep 125 Hz re-publish so gap &lt; `joint_direct_timeout` (0.1 s) |
| Late chunk | Start at `x = (now - t0) * hz`; skip expired knots |
| Limits / max_delta | Validate **whole chunk on receive** (limits + adjacent-step Δ); do **not** apply `0.2 rad` per 125 Hz tick |
| Clock | Sample with `time.monotonic()`; timer only wakes the loop |
| Rollback | Parameter / flag to restore “latest point ZOH” |

## 5. Current vs target data flow

### Current (joints)

```text
Policy 30Hz chunk
  → /skye/policy_action
  → arbiter ChunkPlayer ZOH @ 30Hz
  → (code today: /leader/*/command_abs + inverse map)  ✗ vs docs
  → bridge _pending
  → 125Hz ZOH → /control/joint_command
  → WBC lowpass + OTG
```

### Target (Path A)

```text
Policy 30Hz chunk
  → /skye/policy_action
  → arbiter: mode gate + freshness/rebase + stamp t0
  → forward PolicyActionChunk (follower-space) to bridge
  → bridge: accept chunk (limits + Δ checks) → hold trajectory
  → 125Hz sample(now) linear interp → /control/joint_command
  → WBC lowpass + OTG (unchanged)
```

### Target (Path B)

```text
External 30Hz absolute JointState
  → /follower/*/command_absolute   (unchanged topic)
  → bridge: single-knot / ZOH path (compat)
  → 125Hz re-send latest
```

Path B does **not** invent a fake chunk. Optional later: Path B publishers may switch to the chunk topic for the same interpolator.

### Gripper (unchanged)

```text
/leader/*/gripper_command → threshold → set_closed on edge
WBC gripper I/O ~20Hz (internal; not bridge resampling)
```

## 6. Sampling core

Pure function (no ROS), shared by unit tests and bridge:

```text
x = (now - t0) * hz
if x <= 0:           return chunk[0]
if i = floor(x); i >= H-1: return chunk[H-1]
f = x - i
return (1-f)*chunk[i] + f*chunk[i+1]
```

- `hz = 1/dt` from message `dt` (message already has `dt`; no required new `hz` field).
- Dual-arm: same `t0`/`hz`, interpolate left and right independently.
- Gripper arrays in the chunk are **ignored** by this joint interpolator (gripper stays on existing topics).

### Boundaries

| Condition | Behavior |
|-----------|----------|
| `now <= t0` | Hold knot 0 |
| `now` past last interval | Hold knot `H-1` (no extrapolation) |
| New chunk replaces old | Instant switch of active trajectory; OTG smooths |
| Stamp in future | Hold knot 0 until `t0` |
| Stamp far in past | Jump into mid-chunk via `x`; if fully expired, hold last |

## 7. Interfaces

### 7.1 `PolicyActionChunk` (existing)

```text
std_msgs/Header header   # stamp = t0 for knot 0 (see §8)
string policy_version
uint32 chunk_size
float64 dt               # ACTION dt; hz = 1/dt
float64[] left_joints    # H * 7 flat
float64[] right_joints
float64[] left_gripper   # unused by joint interpolator
float64[] right_gripper
```

**Assumption (explicit):** producers set `header.stamp` to “knot-0 time = observation time + inference delay compensation” in a clock domain agreed with the consumer. If stamp is missing/`0`, receiver anchors `t0` to local receive monotonic time (documented fallback; sacrifices obs alignment).

No msg field change required for v1. If producers cannot stamp correctly, add an optional float64 `t0_offset_s` later — **not in v1**.

### 7.2 Arbiter → bridge

**Preferred (docs-aligned):**

| Topic | Type | Notes |
|-------|------|-------|
| `/skye/policy_action` | `PolicyActionChunk` | unchanged input |
| `/follower/policy_action_chunk` | `PolicyActionChunk` | arbiter forwards after AUTONOMOUS checks; stamp may be rewritten to local-consistent t0 |
| `/follower/{side}/command_absolute` | `JointState` | Path B / hold / emergency single poses only |

Remove AUTONOMOUS 30 Hz joint publishing to `/leader/*/command_abs` (or remap it only as a temporary debug alias — default off).

Arbiter keeps:

- Mode machine (HUMAN / AUTONOMOUS / HANDOVER / FAULT)
- Chunk freshness vs return-to-auto
- Optional step0 rebase vs feedback (`chunk_continuity`)
- HUMAN relative forward to `/leader/*/command`
- Hold / sync services

Arbiter drops (for joints in AUTONOMOUS):

- 30 Hz `ChunkPlayer` ZOH → abs JointState stream as the **primary** command path

`ChunkPlayer` may remain for gripper policy sampling / tests, or be slimmed later; joint command path must not depend on its ZOH output.

### 7.3 Bridge

New state per session (or dual-arm shared trajectory object):

- Active `(left_knots, right_knots, t0_mono, hz, H)`
- Feature flag: `interpolate_action_chunk` (default **true** once landed; can ship default false for first bench)

On chunk receive (safety split — matches operator intent):

1. Validate sizes, finite values, `dt > 0`.
2. **Hard joint limits:** clamp each knot into `[min, max]` (same as today’s `clamp_to_limits`). Near a stop → compress into safe range; do not reject only for sitting near a limit.
3. **Per-step jump:** after clamp, if any adjacent `|q[i+1]-q[i]| > max_delta_per_cycle` (0.2 rad per 30 Hz step today) → **reject whole chunk**, keep previous trajectory, log. Sudden near→far jump is not silently squashed into a slow crawl inside the interpolator.
4. Map `header.stamp` → `t0_mono` (§8).
5. Replace active trajectory; do not soft-blend.

On 125 Hz tick:

1. `now = time.monotonic()`
2. `q = sample(active, now)` for arms that have an active chunk
3. Publish `/control/joint_command` as today
4. Refresh command timeout from sample time while holding tail so WBC does not time out

Path B / relative teleop: unchanged entry points; absolute single pose still uses `accept_absolute` + `_pending` ZOH.

## 8. Timebase

| Clock | Use |
|-------|-----|
| `time.monotonic()` | Trajectory `t0_mono`, `sample(now)`, command timeout age |
| ROS `/clock` | Message stamps on published JointCommand / JointState for logging only |
| Policy `header.stamp` | Converted once at receive into `t0_mono` |

**Conversion at receive (recommended):**

```text
age_ros = ros_now - header.stamp     # if stamp valid
t0_mono = mono_now - age_ros
```

If stamp invalid/zero: `t0_mono = mono_now` (start from knot 0 “now”).

**Cross-machine:** Prefer existing `sync_remote_clock` for ROS stamp alignment. Interpolation correctness depends on **local** `t0_mono` anchoring more than absolute wall time. Document that unsynced ROS stamps only affect how far into the chunk we start, not the 125 Hz sample cadence.

## 9. Limits and `max_delta`

Two different protections (do not conflate):

| Check | Meaning | Action |
|-------|---------|--------|
| Hard joint limit | Pose outside mechanical/software stop | **Clamp** into `[min,max]` (compress into safe range) |
| `max_delta_per_cycle` | Step-to-step jump too large vs last/adjacent knot | **Reject** (chunk) or rate-limit (Path B single msg, today’s `limit_delta`) |

| Path | Hard limits | max_delta |
|------|-------------|-----------|
| Chunk (Path A) | Clamp every knot on receive | Adjacent knots after clamp: if any `\|Δ\| > max_delta` → reject chunk |
| Single abs (Path B) | `accept_absolute` clamp | vs `last_command` with `limit_delta` (today) |
| Relative teleop | unchanged | unchanged |

**Do not** scale `0.2` → `0.2 * 30/125` on every 125 Hz tick. That would redefine safety and could falsely treat normal interpolated micro-steps as fine while still allowing a bad 30 Hz knot through. Tick samples inherit geometry already validated at 30 Hz knot spacing.

## 9.2 Is `max_delta_per_cycle=0.2` too small?

Math check (user concern):

| Quantity | Value |
|----------|-------|
| Cap per 30 Hz step | `0.2 rad ≈ 11.5°` |
| Implied max joint rate | `0.2 × 30 ≈ 6 rad/s ≈ 344 °/s` |
| Typical policy step (from problem stmt) | `~3°/frame ≈ 0.052 rad` ≪ 0.2 |

So **yes**: at 30 Hz you may not jump more than ~11.5° **per step** under this cap — that reading is correct. It is **not** “the whole motion can only travel 11°”; it is a **per-step** safety ceiling. Typical VLA steps (~3°) sit well under it (~3.8× headroom).

Whether 0.2 is too tight depends on peak commanded step size. Keep default for v1 (matches today’s bridge param); raise via `max_delta_per_cycle` in yaml if real chunks are rejected. Do not silently raise in code without measuring rejected-chunk rate on hardware.

## 9.1 Will denser 125 Hz refs make the arm slower?

**No — not if timebase is preserved.** Linear interpolation inserts poses **on the same segment** between knot `i` and `i+1`, still arriving at knot `i+1` at `t0 + (i+1)/hz`. Intended joint speed stays `Δq * hz`.

```text
30 Hz knots:     a -------- b -------- c     (Δt = 1/30, speed = Δq/Δt)
125 Hz lerp:     a···a'···b···b'···c         (same a→b duration, smaller steps)
```

This is **not** “more waypoints ⇒ longer total time”. Slowdown usually comes from giving each waypoint a fixed dwell, or from treating every sample as a new long-horizon move. Our `sample(now)` is time-parameterized; WBC still sees a moving target at ~policy speed.

**Assumption to verify on hardware:** JOINT_DIRECT + TrackingOTG tracks the latest reference with vel/acc caps; denser, consistent refs should reduce stair-step chasing, not stretch duration. If SDK docs claim “N waypoints ⇒ N×T”, confirm WBC LatestInput mode does **not** queue them as a timed path — bridge already publishes Latest-style streaming today.

If bench shows unexpected slowdown: first check OTG `vel_scale` / lowpass lag (out of scope for v1), not “too many interpolated points” by itself.

## 10. Human / policy switching

When leaving AUTONOMOUS (takeover / stop / fault):

1. Arbiter stops forwarding chunks.
2. Bridge clears active chunk trajectory (service hold already clears `_pending` / sessions).
3. Relative teleop uses `/leader/*/command` as today.

Both sources must not write conflicting absolute targets. Arbiter remains sole policy upstream; bridge remains sole `/control/joint_command` writer.

## 11. Files to touch

| File | Change |
|------|--------|
| `wbc_robot_bridge/.../chunk_interpolator.py` (new) | Pure `sample()` + chunk validate helpers |
| `wbc_robot_bridge/.../bridge_node.py` | Subscribe chunk topic; tick samples; flag |
| `wbc_robot_bridge/.../relative_session.py` | Keep Path B `accept_absolute`; optional shared limit helpers |
| `wbc_robot_bridge/config/*.yaml` | `interpolate_action_chunk`, chunk topic name |
| `hitl_dagger/.../control_arbiter_node.py` | Forward chunk; stop primary `/leader/*/command_abs` abs stream; publish follower-space |
| `hitl_dagger/.../chunk_player.py` | Optional: add lerp helper or delegate to shared pure module (prefer one shared implementation under bridge or a tiny shared util — **prefer single module in bridge package imported by tests; arbiter only forwards**) |
| `hitl_dagger` tests / recorder topic list | Update expected abs topics |
| `docs/wbc_bridge.md`, `docs/design/dagger_port.md` | Document new chunk topic + interpolation |
| Unit tests (new) | See §12 |

Avoid editing WBC configs and gripper code.

## 12. Unit tests

Pure interpolator tests (no ROS):

1. Constant-slope chunk → constant sampled velocity at 125 Hz.
2. Before `t0` → knot 0; after horizon → last knot.
3. New chunk switch → instantaneous reference change (document discontinuity; no blend).
4. Same `q(t)` when sampling at 125 Hz vs 20 Hz grid.
5. Expired / unordered stamp: start mid-chunk or hold last; reject non-finite / bad sizes.
6. Adjacent Δ and limit validation reject unsafe chunks.

Arbiter/bridge smoke tests updated for topic names and “no 30 Hz abs JointState required for AUTONOMOUS”.

## 13. Hardware verification

1. Log `q_cmd` (`/control/joint_command` or `/follower/*/action_applied`), `q_meas` (`/joint_states`), estimate `dq`.
2. Compare pre/post: 30 Hz ripple on `dq`, lag vs policy knot timeline.
3. `time.perf_counter` around `sample()`; confirm negligible CPU vs 8 ms budget.
4. Confirm command stream never gaps &gt; 0.1 s while holding tail.
5. Takeover → teleop → return still works; gripper unchanged.

## 14. Rollback

- Set `interpolate_action_chunk:=false` → bridge ignores chunk topic for joints; restores Path B-style latest ZOH if abs JointState present.
- Or revert arbiter forward and restore previous abs publisher behind a flag `policy_abs_legacy_jointstate:=true` for one release.

## 15. Open points (explicit assumptions)

1. **Clamp vs reject:** Locked — hard limits **clamp**; oversized step-to-step jump **reject** (see §9).
2. **Chunk size:** Current `ChunkPlayer` hard-requires `chunk_size == 16`. Interpolator should accept any `H >= 2` with valid flat length; keep arbiter rebase helpers updated accordingly.
3. **Who stamps t0:** UniJEPA / policy client must set meaningful `header.stamp`. Until verified, receive-time anchor is the safe fallback.
4. **SDK 500 Hz path:** Spec assumes LatestInput streaming (not a queued timed waypoint list). Confirm on bench that denser 125 Hz refs do not stretch motion time (§9.1).

## 16. Implementation order (after approval)

1. Pure interpolator + unit tests (TDD).
2. Bridge subscribe + tick sample + flag.
3. Arbiter forward + stop legacy abs JointState primary path; fix topic to docs.
4. Update docs + recorder topic list.
5. Bench / sim ripple check; then hardware checklist §13.

## 17. Spec self-review

- No TBD placeholders left unresolved without an explicit assumption.
- Scope is one feature: joint chunk interpolation + docs-aligned abs wiring.
- Path B remains ZOH-compatible; gripper untouched; WBC params untouched.
