# Progress

Exact state, so another session can pick up. Update this file with every milestone.

## Where things are

- Remote: `https://github.com/lumidren/hitchhiker` (public, see D23), branch `main`
- Sealed seed: `.sealed/seed.hex` (git-ignored, never print it, never run on it before the final opening). Fingerprint in `docs/sealed/COMMITMENT.md`.
- Design choices and their reasons: `docs/decisions.md`

## How to work on it

- No dependencies. Rust std, plain JavaScript, Python std. `py -3.12` on Windows, `python3` elsewhere.
- One heavy job at a time, under 2 GB RAM: `bash scripts/heavy.sh <command>`. Batches resume from their output file, so delete `out/NAME.jsonl` to start one again.
- Every README number comes from a file a command wrote. Simulated data is labelled.
- If an ability does not work, reduce the claim.
- Never run the driver on a world of the sealed generator before the one final opening.

## Crates

| Crate | State |
|---|---|
| `hh-link` | done. Wire types, 1 test. |
| `hh-world` | Level 1 scope done, 36 tests. Vehicle physics, development town generator with the yard, traffic (cars only), lidar, radar with wall echoes, wheel, motion, sound. No pedestrians, cyclists, trailers, sealed generator yet. |
| `hh-safety` | done, 17 tests incl. exhaustive gate, ceiling grid, 48 wirings, 2 million fault histories. |
| `hh-driver` | first contact (`contact.rs`), grid, route, futures engine, tracker, hidden traffic, backing up, control. 53 tests. |
| `hh-rig` | loop of world + driver + safety core, whole runs (`run.rs`), blame for contacts (`blame.rs`, decision D12). |
| `hh-bench` | `batch`, `trace` (one run in detail), `belief` (what is taken for a road user against the truth). |
| `hh-app` | placeholder. |

## Measured so far (development worlds, not for the README yet)

First contact, 60 ordinary cars, mounts told: 58 ready, 2 refused wrongly, 0 contacts. Median 252 s.

Whole runs with 10 cars and parked cars, seeds 200 to 339, same seeds each time:

| Version | Arrived | Contact | Left town | Stuck | Timeout | Refused | Hard brakes per km |
|---|---|---|---|---|---|---|---|
| evidence weighed per scan (D18) | 119 | 7 | 5 | 1 | 1 | 7 | 29.2 |
| + the wrong way costs more (D20) | 119 | 6 | 4 | 2 | 2 | 7 | 28.9 |
| + radar may start a track (D21) | 115 | 4 | 7 | 2 | 5 | 7 | 29.6 |
| + no stopping in another's lane (D22) | 114 | 5 | 6 | 2 | 6 | 7 | 37.0 |

Differences of a few runs in 140 are within chance. No claim that the last two rows have fewer contacts. What did change: the fastest contact fell from 11.6 to 6.3 m/s, and braking became more frequent.

With D18 alone: empty streets, seeds 0 to 59: 55 arrived, 1 left, 1 timeout, 3 refused. Seeds 1000 to 1139 with traffic: 114 arrived, 7 contacts.

Results differ slightly between Windows and Linux for the same seed. The cause has not been looked into.

## Status

| Step | State |
|---|---|
| Sealed seed fingerprint, decision log, prior art, identifiability analysis | done |
| Level 1: first contact, driving in town | works, with the failures listed below |
| Level 1: scoring of contacts | done, tested with one staged contact per verdict except solid things |
| Level 1: comparison drivers, confidence intervals, app, `check.sh`, README numbers | pending |
| `docs/budget.md`, `docs/safety-core.md` | referred to, **not written** |
| Level 2, Level 3 | not started |

## Open failures, worst first

1. Contacts with traffic, about 4 in 100 runs, nearly all avoidable by D12. Seeds 235, 249, 254, 259, 319.
2. It leaves the town on the wrong side. Seeds 207, 217, 275, 310, 327, 336.
3. Stuck or out of time in front of a closed way. Seeds 216, 220, 244, 245, 266, 273, 288, 311.
4. Cars refused that could have been learned. Mostly "not enough clear space" and "brake not confirmed".
5. Things that stand still taken for road users. See `hh-bench belief`.
6. The operation budget is overshot now and then: 603,304 of 600,000 at worst in `docs/results/`. Something spends without asking `Ops::can` first.

## Plan

**Rest of Level 1.** Work through the failures above. Comparison drivers: tuned for another car, given the true car, blind to hidden space, always assuming the worst. Confidence intervals. Tests that no preset and no map exist in driving code. The app end to end. `scripts/check.sh` with `--fast`. The two missing documents. README numbers filled by a script.

**Level 2.** Unknown sensor positions. People and cyclists. Changes while driving: trailer, load, burst tyre, ice, another vehicle. Loss of sensors. A map of everything the sensors cannot see, in which silence never counts as empty. What sound and radar are each worth.

**Level 3.** Extreme vehicles and trailers. The sealed generator in its own module, tried with other seeds only and only for well-formed worlds, and the tool that opens it once. A board for a 1:10 scale car with its wiring plan and parts list.

**Last.** The one sealed run.

## Commands

- `bash scripts/dev.sh NAME --from 200 --runs 140 --cars 10 --parked 0.4` tests the driver, runs a batch and lists failures first.
- `bash scripts/belief.sh --from 200 --runs 24` tests the driver and compares belief with truth.
- README figures and numbers: `hh-bench record --seed 215 --cars 10 --parked 0.4 --out docs/results/run.json`, the two batches `docs/results/traffic.jsonl` (`--from 200 --runs 140 --cars 10 --parked 0.4`) and `empty.jsonl` (the same without cars), then `py -3.12 scripts/figures.py` and `py -3.12 scripts/fill_numbers.py`. Delete a batch file before running it again after a change to the driver.
- `hh-bench trace --seed N --cars 10 --parked 0.4 --last S --every TICKS` shows the end of one run.

## Design notes worth keeping

- The safety core has no forward direction, so it cannot brake for an obstacle. It caps speed by proven braking, by twice the fastest speed braked from, and by how far the range sensors can be shown to see. See the module comment in `hh-safety/src/lib.rs`.
- The driver must keep the safety core's own speed reading (`SafetyReport::speed`, reads high) under its ceiling, or its commands get cut.
- Own-body echoes: learned in the yard as cells of the sensor frame that keep returning echoes while the car moves. With mounts known only inside the largest body the car could have.
- Road plane: fitted every scan to echoes under the car's own path, lowest surface wins. Roll comes from a model learned in the yard.
