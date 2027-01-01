# Decisions

The owner was asleep while this was built. Every choice that would normally be a question is logged here with the reason. Newest at the bottom.

## D1. Rust, standard library only, no external crates

The workspace uses nothing from crates.io. A fresh clone builds with `cargo --offline` on any machine with a Rust toolchain. Random numbers, JSON, SHA-256 and the HTTP server are written in the repository. Cost: more code. Gain: reproducible everywhere, nothing to download.

## D2. The sealed seed

32 bytes from the operating system, generated before the first line of driving code. Only the SHA-256 is committed (`docs/sealed/COMMITMENT.md`, first commit). The seed itself sits in `.sealed/seed.hex`, which git ignores, until the single sealed run. The protocol is in the commitment file.

## D3. Five crates, one wall

| Crate | Role | May depend on |
|---|---|---|
| `hh-link` | The wire: raw signals in, three channels out, the four things HITCHHIKER is told. | nothing |
| `hh-world` | The opponent: physics, town, traffic, sensors. The truth lives here. | `hh-link` |
| `hh-safety` | The safety core. Integer arithmetic, no heap. | nothing |
| `hh-driver` | HITCHHIKER. | `hh-link` only |
| `hh-rig` | Wires world, driver and safety core together. Scores runs. | all of the above |

`hh-driver` cannot name a type from `hh-world` because it does not depend on it. A test reads the manifests and the sources and fails if that changes.

## D4. The channel contract

Three channels, each a number in [-1, 1]. Zero on every channel is the rest state: nothing pushed, nothing turned. One channel steers, one drives, one brakes. Which is which, the polarity, the gain, the delay and the limits are unknown. The brake channel only brakes in one polarity. The drive channel drives forward in one polarity and backward in the other.

"Zero is rest" is an interface convention, like "0 V means off". It is not knowledge about a car. Without it no safe first movement is possible, so it is stated here and in the README.

## D5. "A destination direction" is a compass bearing

HITCHHIKER has no map and no position fix. A direction relative to the car's nose would need knowledge of where the nose is, which it does not have when sensor positions are unknown. So the motion stream includes a three-axis magnetometer and the destination is a compass bearing, the way you would tell a hitchhiker "north-east". The simulated magnetometer has noise and a fixed disturbance from the vehicle body.

## D6. "Forward" is chosen, not known

With unknown sensor positions there is no physical test that tells the nose from the tail: a car in reverse is kinematically a rear-steered car going forward. HITCHHIKER therefore picks its own forward: the travel direction in which its ranging sensors cover more. If you mount every sensor facing backwards, it will drive the car backwards and find out how fast reverse can go.

At Level 1 sensor positions are given, so forward is the body's +x.

## D7. Level 1 is told the sensor mounts

Level 1 is defined as "known sensor positions". At Level 1 the told structure carries each sensor's mount. From Level 2 on that field is empty and nothing reads it. The four-item list in the README describes Level 2 and above.

## D8. The "empty area" has walls

An area with nothing in it gives a lidar nothing to measure against, so the metric scale of the wheel signal could only come from integrating the accelerometer. The learning yard is an empty paved lot with a perimeter wall, a few posts and one gate. Empty means no traffic and no people.

## D9. Processor: Teensy 4.1 main, Raspberry Pi Pico 2 safety

Main processor module: PJRC Teensy 4.1 (NXP i.MX RT1062, Arm Cortex-M7, 600 MHz per the NXP data sheet). Plug-in, eight serial ports, two audio interfaces, enough timers for everything on a 1:10 car, no operating system between the code and the clock. Safety microcontroller: Raspberry Pi Pico 2 (RP2350), castellated, from a different vendor and core family than the main processor.

The futures engine's operation budget is derived from the 600 MHz figure in `docs/budget.md`. Timing on the real chip is pending: no board exists and no ARM toolchain is installed here.

## D10. The safety core observes, it does not listen

The safety core takes raw wheel ticks, raw motion samples and raw lidar ranges. It finds the brake channel, the tick scale and the forward beam by watching what the car does, with its own small estimators. The planner cannot tell it anything except the three channel values it would like to send. See `docs/safety-core.md`.

## D11. What "caution" means

Each blind spot carries a caution value. Caution sets the speed at which HITCHHIKER assumes something could come out of that blind spot, between a typical speed and the fastest plausible one. The safe-stop test uses that speed. Evidence of danger can push caution to the maximum in one step. Lack of evidence can lower it only to a floor, and the floor is derived from how often each kind of evidence misses a real hidden road user, measured on development worlds.

## D12. When is a contact "made unavoidable by another road user"

Decided by a counterfactual, not by opinion. For each contact the simulator rewinds to the first moment the other road user was in line of sight of a working sensor, or began its rule-breaking move, whichever is later, and replays with perfect full braking from one sensor cycle after that moment.

- Hit while HITCHHIKER was standing still: caused by the other.
- Other was visible, then moved suddenly, and perfect braking still could not avoid it: caused by the other.
- Other came out of a blind spot and perfect braking from first sight could not avoid it: counted against HITCHHIKER. It was too fast for that blind spot.
- Perfect braking would have avoided it: counted against HITCHHIKER.

## D13. Time base

Sensors and control at 20 Hz (50 ms). Lidar at 10 Hz. Planning decisions at 10 Hz. Truth physics at 1 kHz.

## D14. Road rules without a camera

HITCHHIKER cannot see signs, lights or lane markings. The simulated towns have none. Traffic drives on the right. Every junction is uncontrolled: priority to the right. Other drivers follow that rule, except the ones that do not. Driving on the right and yielding to the right are traffic conventions, not a map and not a car preset.

## D15. It cannot see its own bodywork

No sensor looks at the vehicle's own body. What can be located are the wheels, the axle line and the sensors. The body is at least the box around those and at most the told maximum size. HITCHHIKER plans with the union of every body that fits both facts, and that union shrinks as sensors and axles are located. Overhang beyond the outermost located item is never measured. This is said in the limits.

## D16. Board timing

The board belongs to Level 3 and its files are committed in Level 3. Reading datasheets for it is slow and read-only, so that reading may run in the background during Levels 1 and 2.

## D17. It never learns the weight in kilograms

Force is not measured anywhere, so mass and actuator strength cannot be separated. HITCHHIKER learns what each channel does (acceleration per unit command) and notices when that changes. The ratio between before and after a load is observable. The kilograms are not. Details in `docs/identifiability.md`.

## D18. A road user is a balance of evidence, not a one-time verdict

The old rule asked for one proof and then believed it, or never found the proof and drew a moving car as a wall. Now every scan adds to a balance or takes from it: radar that sees motion, empty ground behind it, solid ground ahead of it, a speed nobody drives at, less distance covered than the speed claims. Measured with `hh-bench belief` on seeds 0 to 23, the rule before this change against the driver with D18 to D22: sightings of moving things that were not there fell from 4517 to 1385, and the share of moving road users within 25 m and in view that were missed fell from 23 % to 10 %. The driver takes other ways through the town in the two cases, so the scenes are not identical. The weights were set by hand on development worlds.

## D19. Other drivers stay as inattentive as they are

Most contacts involve a simulated driver who needs more than a second to react. 15 % of them do. Making them quicker would remove contacts without improving the driving, so the traffic is left alone.

## D20. The wrong way costs more the further it goes

Going back past the start by more than 35 m now counts against a goal. Less than that may be needed to get round a block. The effect measured so far is within chance.

## D21. The radar may start a track by itself

A lidar echo counts as moving only where the ground was seen empty before. Beyond about 30 m hardly any beam shows the ground, so an oncoming car was ignored until late. A moving radar echo now vouches for the lidar echoes around it, or stands in for them. Its bearing is poor, so a track known from radar alone gets its speed from the range rate and hardly any from its position.

## D22. Stopping is only safe where nobody is about to drive

The check for a safe stop ended when the car stood still, so stopping across another driver's lane passed. It now watches the place where the car would stand for three more seconds. If the car is in the way already, stopping further on is not held against it. The price is more braking: 37 hard brakes per km instead of 30.

## D23. The repository is public

The brief asked for a private repository. It was public on GitHub, and on 2027-01-01 the owner chose to keep it that way. The seed for the sealed worlds stays out of git: only its commitment in `docs/sealed/COMMITMENT.md` is published.

## D24. What tells a road user from a wall is fitted, not set by hand

The weights of D18 were guesses. One of them was wrong in a way that caused contacts: "something stands behind it" looked two or three metres back, which is the tail of the same car. Correcting it by hand gave three times as many phantoms. So the tracker now writes down 17 facts about everything it follows, the simulator adds whether it was a road user, and `hh-bench fit` fits a logistic regression over all pairs of those facts.

Two rounds of examples: 64 towns driven with the old weights, 72 with the first fitted ones, because believing other things leads to other scenes. Towns 400 to 571, 167,434 examples, a quarter of the towns kept out to judge. No published result comes from those towns.

On the towns kept out, the drivers that made the examples found 83 % of the real ones and 15 % of what they believed was not there. The fitted weights find 85 % with 7 % not there. In the driver itself, on seeds 200 to 223, moving things that were not there fell from 31 % to 10 % of what it believed. Missed cars stayed at 12 %.

The weights describe what other cars look like to lidar and radar in this simulator. They hold nothing about the car the driver sits in and nothing about any place.

## D25. Tried and dropped: giving way to what it is not sure of

Idea: something with one chance in ten of being a car, on its way here, is given way to. Together with a wider margin behind the tail when backing up. On 280 runs there were 13 contacts instead of 8 and 11 fewer arrivals, and five of the six contacts it was meant for still happened. Neither change is in the driver.
