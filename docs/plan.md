# Autonomous Drone Stack — Overarching Plan

This document outlines the work required to build a complete autonomous control
stack for the AI Grand Prix Virtual Qualifier. It is intentionally
implementation-agnostic: each subtask lists *requirements* and *open questions*
rather than prescribing libraries, algorithms, or architectures. Those choices
are left to whoever owns each subtask.

Source of truth for constraints: `docs/260318_Technical_Spec_0001.pdf`
(VADR-TS-001, Issue 00.01).

---

## 0. Cross-Cutting Constraints (apply to every subtask)

Pulled directly from the technical spec. Every subtask must respect these:

- Communication: **MAVLink v2 over UDP**, MAVSDK-compatible
- Physics rate: **120 Hz**
- Command rate: **50–120 Hz**
- Heartbeat: **≥ 2 Hz**
- Runtime: **Python 3.14.2** known-good (other environments allowed)
- Run duration cap: **8 minutes**
- **No GPS / no global position** — local Cartesian frame only
- **Forward-facing FPV camera** is the only visual input
- Course is **deterministic** across runs (same geometry, same physics)
- **No human interaction** during a timed run (DQ otherwise)

---

## 1. Project Foundation & Tooling

**Goal:** A repo that any team member can clone, install, and run end-to-end
against a stub within minutes.

**Requirements**
- Reproducible Python 3.14.2 environment (lockfile, pinned deps)
- A single command to run the full stack against a stub target
- A single command to run the full test suite
- Code formatting + linting enforced in CI
- Logging convention agreed across modules (structured, timestamped, replay-friendly)
- Configuration system that lets each subsystem be swapped, tuned, or disabled
  without code edits
- Branching / review workflow agreed by the group

**Open questions**
- Mono-repo vs. per-subsystem repos?
- Containerized runtime (Docker) for parity with eventual sim host?
- Where do we host shared artifacts (datasets, model weights, logs)?

---

## 2. MAVLink / MAVSDK Communication Layer

**Goal:** A robust, well-tested client that can talk to the simulator the
moment we get access.

**Requirements**
- Establish and maintain a MAVLink v2 UDP session
- Send heartbeats at ≥ 2 Hz, independent of any other loop
- Subscribe to and decode at minimum:
  - `HEARTBEAT`
  - `ATTITUDE`
  - `HIGHRES_IMU`
  - `ODOMETRY`
  - `TIMESYNC`
- Send at minimum:
  - `SET_POSITION_TARGET_LOCAL_NED`
  - `SET_ATTITUDE_TARGET`
- Configurable command publish rate within the 50–120 Hz window
- Measurable loop jitter and dropped-message metrics
- Graceful reconnect / link-loss handling
- Clean shutdown that leaves the vehicle in a safe state

**Open questions**
- `mavsdk-python` vs. `pymavlink` vs. both?
- How do we expose telemetry to downstream consumers (callbacks, queues, shared state)?
- Do we need a TIMESYNC-driven monotonic clock for the rest of the stack?

---

## 3. Simulator Stub / Offline Test Target

**Goal:** Develop and regression-test the entire stack without simulator access.

**Requirements**
- A standalone process that speaks the same MAVLink v2 UDP dialect as the real sim
- Emits all telemetry messages listed in §2 at representative rates
- Accepts all command messages listed in §2 and applies them to an internal
  rigid-body model with thrust, drag, gravity, and collisions
- Generates a synthetic forward-facing camera frame (even if low-fidelity) so
  perception code has *something* to consume
- Supports scriptable courses: configurable gate poses, obstacles, boundaries
- Deterministic given a seed
- Headless and CI-friendly

**Open questions**
- Roll our own minimal stub, or wrap PX4 SITL / jMAVSim / Gazebo?
- How faithful does the physics need to be? (Enough to tune controllers? Enough
  to train perception?)
- Do we render synthetic frames, or pipe in pre-recorded real-world footage?

---

## 4. State Estimation

**Goal:** Provide the rest of the stack with the best possible estimate of the
vehicle's pose, velocity, and uncertainty, given that GPS is unavailable.

**Requirements**
- Consume IMU and odometry telemetry from the comms layer
- Consume relative-pose corrections from perception (when a gate is in view)
- Produce a continuous estimate of position, orientation, linear velocity, and
  angular velocity in the local frame
- Expose covariance / uncertainty so downstream code can react to drift
- Run at a rate compatible with the control loop
- Handle perception dropouts gracefully (dead reckoning with bounded growth)
- Be testable in isolation against recorded telemetry

**Open questions**
- What does `ODOMETRY` actually contain in this sim? (body-vel? pose? covariance?)
- Is full VIO needed, or is IMU + odometry + gate fixes enough?
- Filter choice (EKF, UKF, complementary, factor graph, learned) — left to owner

---

## 5. Perception — Gate Detection & Relative Pose

**Goal:** Find gates in the camera stream and produce a relative pose estimate
suitable for state-estimation correction and short-horizon planning.

**Requirements**
- Detect gates in a forward-facing FPV image stream
- Estimate the 6-DoF pose of each visible gate relative to the camera
- Output detection confidence and pose covariance
- Run at or above the camera frame rate without starving the control loop
- Robust to motion blur, lighting changes, partial occlusion, and oblique angles
- Distinguish "next gate" from background gates if multiple are visible
- Be trainable / tunable on offline data before sim access
- Be swappable: classical, learned, or hybrid implementations should plug into
  the same interface

**Open questions**
- Vision stream resolution, format, and rate (TBD in a separate spec)
- Are gate dimensions and visual appearance published in advance?
- Which public datasets best approximate the qualifier course?
- On-device inference budget — what's our compute envelope?

---

## 6. Planning — Gate Sequence & Racing Line

**Goal:** Turn "the next few gates" into a smooth, flyable trajectory that the
controller can track.

**Requirements**
- Maintain an ordered list of upcoming gates (from a known course map and/or
  perception)
- Generate a smooth trajectory through the next N gates that respects vehicle
  dynamics and stays within the course boundary
- Re-plan when perception updates the position of an upcoming gate
- Provide a fallback behavior when the next gate is not visible and the estimator
  is uncertain (e.g., search pattern, slow-down, last-known-normal pursuit)
- Produce setpoints in a form the controller accepts (position, velocity, attitude,
  or rate — owner's choice, but must be consistent)
- Be testable against canned gate sequences

**Open questions**
- Is the gate order announced in advance, or must it be discovered?
- Are gate poses given exactly, or only approximately?
- Aggressiveness tuning: do we optimize for "finish reliably" or "fastest lap"
  in Round One?
- How do we handle obstacles (vertical and horizontal) listed in the spec?

---

## 7. Control

**Goal:** Track planner setpoints accurately and stably across the full flight
envelope.

**Requirements**
- Accept setpoints from the planner in whatever form is agreed
- Output `SET_POSITION_TARGET_LOCAL_NED` and/or `SET_ATTITUDE_TARGET` commands
- Run within the 50–120 Hz command-rate window with bounded jitter
- Stable across the speed range we expect to fly
- Tunable without code changes (gains, limits, rate caps in config)
- Safe failure modes: saturation handling, integrator anti-windup, command-loss
  hold behavior
- Unit-testable against a simple Python rigid-body model
- Tunable against the simulator stub (§3) before sim access

**Open questions**
- Position-target vs. attitude-target as primary control surface?
- Cascaded vs. flat / differential-flatness vs. learned?
- Do we need an explicit OFFBOARD-mode arming sequence?

---

## 8. Mission / Run Orchestration

**Goal:** A top-level state machine that runs a full qualifier attempt from
arm to finish without human input.

**Requirements**
- Bring up all subsystems in the correct order, verify health
- Handle arming and mode transitions required by the simulator
- Drive the run from start gate → intermediate gates → finish gate
- Respect the 8-minute cap and abort cleanly if exceeded
- Detect and respond to terminal conditions (crash, link loss, perception
  collapse, controller divergence)
- Produce a structured run summary (gates passed, time, failure reason if any)
- Zero human interaction once started (per spec §7 — DQ otherwise)

**Open questions**
- What does "start" actually look like in this sim? (A trigger message? Pose?)
- What does collision behavior look like? (Reset, freeze, time penalty?)
- Do we need a pre-flight self-test gate that blocks the run if subsystems are
  unhealthy?

---

## 9. Logging, Replay & Offline Analysis

**Goal:** Every run — sim or stub — produces enough data to debug, tune, and
regress against later.

**Requirements**
- Record all inbound telemetry, all outbound commands, all perception outputs,
  all planner setpoints, and all internal state-estimator outputs, with timestamps
- Record camera frames (or a representative subset) alongside telemetry
- A replay tool that can re-run any subsystem against logged inputs
- A diff tool that compares two runs on the same course
- Storage convention: where do logs live, how are they named, what gets kept?

**Open questions**
- Log format (rosbag-style, parquet, JSONL, custom)?
- How much do we record at full rate vs. downsample?
- Do we anonymize / strip anything before sharing logs in the group?

---

## 10. Test Strategy

**Goal:** Catch regressions before they reach the simulator, where iteration is
slow and contested.

**Requirements**
- Unit tests for each module (comms, estimator, perception, planner, controller)
- Integration tests that run the full stack against the stub on canned courses
- Perception evaluation harness on labeled offline datasets
- Controller evaluation harness with pass/fail criteria on tracking error
- A "smoke run" that the whole group can run in under a minute before pushing
- CI that runs all of the above on every PR

**Open questions**
- What's our coverage bar? (Numbers are usually a trap, but *some* signal helps.)
- Do we run perception eval in CI, or only nightly?

---

## 11. Pre-Sim Checklist (do these before access drops)

A short list of things that should be *done*, not *in progress*, the day we
get the simulator:

- [ ] Python 3.14.2 environment reproducible on every group member's machine
- [ ] Comms layer connects to PX4 SITL (or equivalent) and exchanges all
      messages in §2
- [ ] Stub simulator runs headless and is used in CI
- [ ] Controller tunes cleanly against the stub on a straight-line and a
      gate-pair test
- [ ] Gate detector trained on at least one public dataset, with a published
      eval number
- [ ] Logging + replay round-trip works end-to-end
- [ ] Mission orchestrator can complete a full stub run with no human input

---

## 12. Open Questions for Organizers

Things the spec leaves unanswered that materially affect design choices.
Worth chasing down before the simulator drops:

- Vision stream resolution, encoding, frame rate, and latency (spec §4.6 defers
  this to a separate document)
- Exact contents and frame of `ODOMETRY` (does it include velocity? pose?
  covariance?)
- Local-frame origin: published, or inferred from the start gate?
- Gate count, dimensions, visual appearance, and whether the order is announced
- Collision behavior: soft reset, hard fail, or time penalty?
- Required arming / mode-transition sequence
- Boundary-violation behavior
- Whether `SET_POSITION_TARGET_LOCAL_NED` and `SET_ATTITUDE_TARGET` can be
  interleaved or must be chosen up-front
- Network characteristics of the UDP link on race day (latency, jitter, loss)
