# HITCHHIKER

**Any car. No map. It figures it out.**

A self-driving brain that gets into a car it has never met. Nobody tells it the wheelbase, the weight, the brake strength, where the sensors sit, or which wire steers. It finds out. Then it drives through a town it has never seen.

> **Simulation only.** It does not recognise objects in real camera images. It is not for public roads. Read [the limits](#limits) before anything else.

> **This README was written first.** Parts marked `PLANNED` are not built yet. Every number that appears here later is written by a script from a file a command produced.

---

## What it does

| | Ability | In one line | Status |
|---|---|---|---|
| 1 | **MEETS the car** | Small, safe movements reveal how it steers, accelerates and stops. | `PLANNED` |
| 2 | **FINDS its own eyes** | Works out where each sensor is mounted and which way it points. | `PLANNED` |
| 3 | **IMAGINES** | Tests many possible futures before each decision. | `PLANNED` |
| 4 | **FEARS THE HIDDEN** | Treats every blind spot as somewhere a person could be. | `PLANNED` |
| 5 | **ADAPTS** | Notices when the car or the road changes mid-drive. | `PLANNED` |
| 6 | **SURVIVES** | Loses sensors one by one, gets more careful, stops when it no longer knows enough. | `PLANNED` |

## What it is told

Four things. Nothing else.

1. The type of each sensor stream ("this one is a lidar with 240 beams").
2. A destination direction ("north-east").
3. The speed limit.
4. A rough maximum vehicle size, so the first movements are safe.

It gets raw signals and three unlabelled control channels. One of them steers. One drives. One brakes. It is not told which.

There is no per-car preset and no stored map anywhere in the driving code. A test enforces that.

## The demo `PLANNED`

A local web app. You design a strange vehicle: size, weight, steering, brakes, delays, tyres, and sensors stuck on at odd positions. You press **HIDE**. HITCHHIKER learns the car in an empty yard, then drives through a town it has never seen.

While it drives you can attach a trailer, load it, burst a tyre, ice the road, swap the whole vehicle, cover a sensor, or hide a child behind a parked van. **REVEAL** compares what it believes with the truth. All of it is computed live. Nothing is scripted.

## First contact

It never skips a step.

1. **Standing still.** Check signals, noise, which way gravity points.
2. **Tiny pulses at walking speed.** Find which channel steers, drives and brakes. Find direction, delay and limits. Prove the brake works before going any faster.
3. **Gentle curves.** Learn turning behaviour and sensor positions. Some positions cannot be learned without turning, so it plans movements that reveal them.
4. **Progressive braking.** Learn stopping distance and available grip, with uncertainty.
5. **Unlock speed** only as certainty grows.

If it cannot learn enough, it refuses to drive and says why.

What can be learned, from which movement, and what stays ambiguous forever: [docs/identifiability.md](docs/identifiability.md). Written before the algorithms.

## Three levels

Each level is finished, tested, documented and pushed before the next one starts.

| Level | Scope | Status |
|---|---|---|
| **1** | Ordinary cars, known sensor positions, empty roads and simple traffic. Learns the car, drives, app works end to end. | `IN PROGRESS` |
| **2** | Unknown sensor positions, hidden people, body changes, sensor loss, full traffic. | `PLANNED` |
| **3** | Extreme vehicles and trailers, the board, the scale-car plan, the sealed final test. | `PLANNED` |

## The opponent

The world it drives in is written to be harder than the model in its head. `PLANNED`

- Rust, seeded, repeatable.
- Vehicle physics with different equations from the driver's own model: load transfer, tyre behaviour, trailers, delays, wear.
- Raw lidar and radar returns, wheel, motion and sound signals, with errors and failures. No object lists.
- Traffic, cyclists, pedestrians, parked vehicles, junctions, weather. Other road users sometimes break the rules.
- The driver cannot read the true state and shares no code with the world. The crate structure enforces it. A test checks it.

## The sealed test

At least 1,000 vehicle and town combinations that development never touched. The seed's fingerprint was committed before the first algorithm: [docs/sealed/COMMITMENT.md](docs/sealed/COMMITMENT.md). It is opened once. Nothing is tuned on it.

## Results `PLANNED`

Nothing measured yet. This section will show, worst cases first:

- Contacts per distance driven, impact speed, and whether another road user made the contact unavoidable.
- Vehicles learned correctly, wrongly, or refused, and the learning distance needed.
- Comparison with four other drivers: one tuned for a different car, one given the true car data, one without hidden-world reasoning, one that always assumes the worst.
- Recovery time after a trailer, a load, a puncture, ice, or a vehicle swap.
- Performance after losing each sensor, and successful safe stops.
- Time lost and unnecessary braking. A car that never moves is not safe. It is useless.
- What each major feature is worth when switched off.
- Confidence intervals and a gallery of failures with causes.

## The board `PLANNED`

One board for a 1:10 scale car. Main processor module, separate safety microcontroller, motion sensor, ports for lidar, radar, microphones and wheel sensors, steering and motor outputs, and an emergency stop that cuts motor power without software.

It is designed for a toy-sized car in a closed room. It has no way to connect to a full-size road vehicle, on purpose.

## Limits

- **Simulation only.** No real car has been driven by this code.
- **It does not recognise objects in real camera images.** It has no camera at all. It sees ranges, echoes, wheel ticks, motion and sound. It cannot read a sign, a traffic light or a lane marking. This is the biggest gap between this project and real self-driving.
- **Never for use on public roads.**
- The simulated world is simpler than the real one, even where it tries to be mean.
- Next real step: a 1:10 car in a closed indoor area.

## Prior art

Adapting a driving system to a new vehicle is active research. So is hearing or radar-sensing road users around corners, and planning around blind spots. None of that is new here. See [docs/prior-art.md](docs/prior-art.md) `PLANNED`.

What this project adds is the combination, in one open and testable place: blind self-discovery of the vehicle, finding the sensors, reasoning about the hidden world, and surviving sensor loss.

## Run it `PLANNED`

```
scripts/check.sh          # verify everything locally
scripts/check.sh --fast   # skip the long simulations
```

## Licence

MIT. By lumidren.
