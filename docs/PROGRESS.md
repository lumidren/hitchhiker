# Progress

Exact state, so another session can pick up. Update this file with every milestone.

## Where things are

- Repo: `C:\Users\mgoma\Desktop\Security Assignments\hitchhiker`
- Remote: `https://github.com/lumidren/hitchhiker` (private), branch `main`
- Sealed seed: `.sealed/seed.hex` (git-ignored, never print it, never run on it before the final opening). Fingerprint in `docs/sealed/COMMITMENT.md`.
- Choices made without asking: `docs/decisions.md`

## Rules of this build (from the brief)

- No installs. `cargo --offline -j 2`, Node, git, `py -3.12`. No gh, KiCad, ARM toolchain, WASM target, ML frameworks, Docker.
- One heavy job at a time, under 2 GB RAM. Long jobs resumable. Use `bash scripts/heavy.sh <command>`.
- Commit as lumidren, small commits, no co-author trailer. Push after each milestone.
- Every README number comes from a file a command wrote. Simulated data is labelled.
- If an ability does not work, reduce the claim.
- Edit source files with the editor tools or a Python script that asserts each replacement, never with a shell heredoc that contains backslashes.

## Crates

| Crate | State |
|---|---|
| `hh-link` | done. Wire types, 1 test. |
| `hh-world` | Level 1 scope done, 36 tests. Vehicle physics, development town generator with the yard, traffic (cars only), lidar, radar with wall echoes, wheel, motion, sound. No pedestrians, cyclists, trailers, sealed generator yet. |
| `hh-safety` | done, 17 tests incl. exhaustive gate, ceiling grid, 48 wirings, 2 million fault histories. |
| `hh-driver` | first contact done (`contact.rs`), senses, odometry, knowledge, wheel-scale watch. **No driving after first contact yet.** |
| `hh-rig` | loop of world + driver + safety core. Test `first_contact_on_ordinary_cars` (set `HH_CARS=60` for the big batch). `trace_first_contact` is an ignored test that prints a per-second trace: `HH_SEED=18 HH_FROM=100 cargo test --offline -j 2 -p hh-rig trace_first_contact -- --ignored --nocapture`. |
| `hh-bench`, `hh-app` | placeholders. |

## Measured so far (development worlds, not for the README yet)

- First contact on 60 random ordinary cars, Level 1 (sensor mounts told): 58 ready, 2 refused wrongly, 0 contacts. Median learning time 252 s. Tightest-turn curvature within 10 % of the truth for 55 of 58.

## Status

| Step | State |
|---|---|
| Sealed seed fingerprint committed | done |
| README first, planned parts marked | done |
| Private GitHub repo, first push | done |
| Decision log | D1 to D17 |
| Identifiability study (analysis) | done, numbers section pending |
| Prior art | done (`docs/prior-art.md`, written by a research agent, reviewed) |
| Level 1: first contact | done |
| Level 1: driving in town (grid, route, futures engine, control) | **next** |
| Level 1: scoring in the rig, bench, app, docs, push | pending |
| Level 2 | not started |
| Level 3 | not started |

## Next actions

1. `hh-driver`: local grid from echoes, route from free space toward the destination bearing, futures engine with the operation budget, low-level control. Hand over from `Contact` when it is done.
2. `hh-rig`: run to arrival, contact, refusal or timeout; scoring; comparison drivers.
3. `hh-bench` and `hh-app`.
4. `scripts/check.sh`, README numbers from files, push Level 1.

## Design notes worth keeping

- The safety core has no forward direction, so it cannot brake for an obstacle. It caps speed by proven braking, by twice the fastest speed braked from, and by how far the range sensors can be shown to see. See the module comment in `hh-safety/src/lib.rs`.
- The driver must keep the safety core's own speed reading (`SafetyReport::speed`, reads high) under its ceiling, or its commands get cut.
- Own-body echoes: learned in the yard as cells of the sensor frame that keep returning echoes while the car moves. With mounts known only inside the largest body the car could have.
- Road plane: fitted every scan to echoes under the car's own path, lowest surface wins. Roll comes from a model learned in the yard.
