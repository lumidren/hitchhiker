<picture>
  <source media="(max-width: 600px) and (prefers-color-scheme: dark)" srcset="docs/img/hero-phone-dark.svg">
  <source media="(max-width: 600px)" srcset="docs/img/hero-phone-light.svg">
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/hero-dark.svg">
  <img alt="HITCHHIKER. Any car. No map. It figures it out. A recorded run seen from above: tangled loops in a walled yard while it meets the car, then one line across a town to the destination." src="docs/img/hero-light.svg" width="100%">
</picture>

A self-driving brain that gets into a car it has never met. Nobody tells it which wire steers. Nobody tells it how hard the brake bites. It tries, carefully, until it knows. Then it drives across a town it has never seen.

The picture above is a real run, drawn from its log. Orange is the car being met. Blue is the drive.

> **Simulation only. Never for public roads.** It has no camera and recognises no objects. Level 1 of 3 is in progress. Read [the limits](#limits).

## Why it exists

Most self-driving systems are built around a car somebody has already measured. How it steers, how it stops, where each sensor sits. Move that driver to another car and much of this has to be measured or trained again.

Cars do not hold still either. Hitch a trailer, load the back, burst a tyre, knock a sensor, and the measurements are wrong.

So this project asks a simple question. **How much can a driver find out on its own, and does it know when that is not enough?**

## What you get

- **A driver that learns the car itself.** It finds the steering, the drive and the brake, measures them, and drives. Or it refuses, and says why.
- **A world built to catch it out.** A repeatable simulator with towns, traffic, late brakes and noisy sensors. The same seed builds the same town again.
- **A small safety core.** Separate code that holds the speed down to what the brakes have proven. The clever part cannot switch it off.
- **Results you can check.** Every run behind this page is kept, the crashes too. Every result comes from a file in this repo.

It is made for learning and research: unknown vehicles, small robots, and one day a 1:10 scale car. Still to come are [a live demo and more](#what-works-today).

## It starts with three wires

One steers. One drives. One brakes. It is not told which, or which way round, or how late they answer.

<picture>
  <source media="(max-width: 600px) and (prefers-color-scheme: dark)" srcset="docs/img/wires-phone-dark.svg">
  <source media="(max-width: 600px)" srcset="docs/img/wires-phone-light.svg">
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/wires-dark.svg">
  <img alt="The signals on three unlabelled wires during first contact. Each wire is grey until the driver has worked out whether it drives, steers or brakes. Speed stays at a walk until the brake is proven, then the test stops get faster." src="docs/img/wires-light.svg" width="100%">
</picture>

In this run it believed the tightest turn was <!--n:run.radius-->4.2<!--/n--> m in radius. The truth was <!--n:run.true_radius-->4.3<!--/n--> m. It never goes faster than a walk until a separate safety core has felt the brake work too.

**<!--n:meet.learned-->405<!--/n--> of <!--n:meet.runs-->420<!--/n--> cars learned.** About <!--n:meet.minutes-->4<!--/n--> minutes each. **<!--n:meet.contacts-->0<!--/n--> things touched** while learning. The rest it refused to drive, and said why.

What can be learned from which movement, and what stays unknowable: [docs/identifiability.md](docs/identifiability.md).

## Then it imagines

Ten times a second it plays its own steering forward along a fan of paths, with the traffic moving too. Anything it might not be able to stop from is dropped. Only then does it care about getting there.

<picture>
  <source media="(max-width: 600px) and (prefers-color-scheme: dark)" srcset="docs/img/moment-phone-dark.svg">
  <source media="(max-width: 600px)" srcset="docs/img/moment-phone-light.svg">
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/moment-dark.svg">
  <img alt="One decision. On the left the true scene, with a car crossing ahead. On the right the lidar echoes the driver gets, the moving car it has picked out, and its fan of paths: one chosen, some kept, some dropped." src="docs/img/moment-light.svg" width="100%">
</picture>

Every decision comes with its reason, in words. Each one has a budget of 600,000 counted operations, set for a small microcontroller. The busiest so far took <!--n:ops.peak-->603,721<!--/n-->: slightly over, and on the list to fix. Timing on a real chip has not been measured.

## Every run, nothing hidden

<picture>
  <source media="(max-width: 600px) and (prefers-color-scheme: dark)" srcset="docs/img/outcomes-phone-dark.svg">
  <source media="(max-width: 600px)" srcset="docs/img/outcomes-phone-light.svg">
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/outcomes-dark.svg">
  <img alt="Each development run as one square, for empty streets and for streets with traffic and parked cars, coloured by outcome: arrived, refused, got lost or stuck, contact." src="docs/img/outcomes-light.svg" width="100%">
</picture>

| | Empty streets | Traffic and parked cars |
|---|---:|---:|
| Arrived | <!--n:empty.arrived-->123<!--/n--> of <!--n:empty.runs-->140<!--/n--> | <!--n:traffic.arrived-->231<!--/n--> of <!--n:traffic.runs-->280<!--/n--> |
| 95% interval | <!--n:empty.interval-->81 to 92%<!--/n--> | <!--n:traffic.interval-->78 to 87%<!--/n--> |
| Contacts | <!--n:empty.contacts-->0<!--/n--> | <!--n:traffic.contacts-->8<!--/n--> |
| ...that it could have avoided | <!--n:empty.avoidable-->0<!--/n--> | <!--n:traffic.avoidable-->8<!--/n--> |
| Fastest closing speed in a contact | – | <!--n:traffic.worst-->43<!--/n--> km/h |
| Distance driven | <!--n:empty.km-->58<!--/n--> km | <!--n:traffic.km-->116<!--/n--> km |
| Average speed when it arrives | <!--n:empty.speed-->16<!--/n--> km/h | <!--n:traffic.speed-->11<!--/n--> km/h |
| Hard brakes per km | <!--n:empty.hard-->13<!--/n--> | <!--n:traffic.hard-->33<!--/n--> |

**The bad news first.** One contact every <!--n:traffic.km_per_contact-->14<!--/n--> km in traffic is far too many. "Could have avoided" is not a guess: each contact is replayed with the brakes on, and if stopping would have prevented it, it counts against the driver. It is also slow, and it brakes too hard too often. That is what is being worked on.

These towns come from the generator it was developed on. The final exam is different: at least 1,000 sealed cars and towns from another generator, [committed to before the first algorithm was written](docs/sealed/COMMITMENT.md), opened once. It is still sealed.

## It cannot cheat

<picture>
  <source media="(max-width: 600px) and (prefers-color-scheme: dark)" srcset="docs/img/wall-phone-dark.svg">
  <source media="(max-width: 600px)" srcset="docs/img/wall-phone-light.svg">
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/wall-dark.svg">
  <img alt="The world sends raw signals to the driver. The driver sends three numbers to the safety core. The safety core decides what reaches the car." src="docs/img/wall-light.svg" width="100%">
</picture>

The driver is a separate crate. Its only dependency is the format of the raw signals, so the truth is not something it can import. There is no car preset and no stored map in it.

The **safety core** is small, uses whole numbers only, and depends on nothing. It measures speed and braking itself, from the raw sensors. It caps speed at what has been proven and stops the car if the driver goes quiet. It cannot see obstacles, and does not pretend to.

## What works today

| | | |
|---|---|---|
| **MEETS the car** | Finds steering, drive and brake. Measures them. Or refuses. | ✅ works |
| **IMAGINES** | Plays futures, keeps only those it can stop from. | ✅ works |
| **FEARS THE HIDDEN** | Slows for cars that could come out of a blind side road. People are next. | 🟡 partly |
| **FINDS its own eyes** | Works out where its sensors are mounted. Today it is told. | ⬜ Level 2 |
| **ADAPTS** | A trailer, a load, a burst tyre, ice, another car. | ⬜ Level 2 |
| **SURVIVES** | Loses sensors one by one, slows down, stops safely. | ⬜ Level 2 |

Also to come: the live demo where you design the car yourself, comparison drivers, extreme vehicles, a board for a 1:10 scale car, and the sealed exam.

## Try it

Needs Rust and Python. No packages, no network.

```
cargo build --release --offline -p hh-bench

# one run, in detail: what it believed next to what was true
target/release/hh-bench trace --seed 215 --cars 10 --parked 0.4 --last 20

# many runs, one line of JSON each
target/release/hh-bench batch --from 200 --runs 20 --cars 10 --parked 0.4
```

Every figure on this page is drawn by [`scripts/figures.py`](scripts/figures.py) and every result is filled in by [`scripts/fill_numbers.py`](scripts/fill_numbers.py), both from [`docs/results/`](docs/results).

## Limits

- **Simulation only.** No real car has been driven by this code.
- **It does not recognise objects in camera images.** It has no camera. It cannot read a sign, a traffic light or a lane marking. This is the biggest gap to real self-driving.
- **Never for use on public roads.**
- **It is still told where its sensors are.** That ends with Level 2.
- There are no pedestrians or cyclists in the simulated towns yet.
- The next real step is a 1:10 car in a closed room.

## Prior art

Adapting a driver to a new vehicle is active research. So is seeing around corners by radar or sound, and planning around blind spots. None of that is new here. What this project tries is all of it together, in one open place where it can be tested. [docs/prior-art.md](docs/prior-art.md) says who did what.

Design choices and their reasons are in [docs/decisions.md](docs/decisions.md).

MIT. By lumidren.
