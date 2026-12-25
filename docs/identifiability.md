# Identifiability study

Written before the algorithms. It answers one question for every unknown: **can this be learned at all, from which movement, how well, and what stays ambiguous no matter what?**

The algorithms in `hh-driver` are built on the answers. Where the answer is "it cannot be learned", the driver does not pretend. It carries the ambiguity as a bound and plans inside it.

Section 10 holds the numbers measured in simulation after the estimators existed. Sections 1 to 9 are the analysis that came first.

## 0. What is available

Signals, 20 times a second:

| Signal | Raw content | Noise assumed in this study |
|---|---|---|
| Wheel | Tick counts per sensor. Ticks per metre unknown. | plus or minus one tick per reading |
| Motion | Specific force (3 axes), rotation rate (3 axes), magnetic field (3 axes), in the sensor's own frame | 0.05 m/s² and 0.003 rad/s per reading, slow bias |
| Lidar | Range per beam. Beam directions in the sensor's own frame are part of the sensor type. | 0.02 m, dropouts |
| Radar | Detections: range, bearing in the sensor's frame, radial speed, strength | 0.15 m, 1.5°, 0.12 m/s, clutter |
| Sound | Power per arrival-delay bin for a microphone pair | broad, noisy |

Controls: three channels, values in [-1, 1], zero is rest (decision D4).

Told: sensor types, a compass bearing, the speed limit, a rough maximum size.

Notation: `v` speed of the kinematic centre, `w` yaw rate, `k` curvature of the path, `u` a channel value, `L` wheelbase, `T` track, `g` 9.81 m/s².

## 1. Which channel does what

| Question | Movement that answers it | Observable |
|---|---|---|
| Which channel drives | One-channel pulses from rest | Only the drive channel produces ticks from rest |
| Drive polarity | The two signs of the drive pulse | They move the car in opposite directions (opposite acceleration vectors) |
| Which channel brakes | Pulses on the other two channels **while rolling** | Ticks slow down faster than coasting |
| Brake polarity | Both signs | Only one sign brakes |
| Which channel steers | The remaining channel, while rolling | Yaw rate about the gravity axis, proportional to speed |
| Steering polarity | Both signs | Opposite yaw. "Left" is defined by the gravity vector, so no convention is needed. |

Order matters. Nothing can be learned about braking or steering until something rolls, so the drive channel must be found first, at walking speed, with coasting as the only way to stop. That is why the first pulses are tiny.

**Ambiguous forever:** which end of the car is the front. A car in reverse and a rear-steered car going forward produce the same signals. See D6: forward is chosen by sensor coverage.

**Refusal cases:** no channel moves the car; no channel brakes; the steering channel produces no yaw.

## 2. Delays

A channel behaves like a dead time `tau` followed by a lag `T`. After a step the response is

```
y(t) = G * (1 - exp(-(t - tau) / T))      for t > tau
```

What matters for stopping is the time lost before the brake bites. The distance lost is `v * (tau + T)`. And `tau + T` is exactly the area between the step and the normalised response:

```
tau + T = integral of (1 - y(t)/G) dt
```

So **the sum is identifiable from one step**, without resolving the shape. With response noise `s` per reading, step height `G`, window `W` and sample time `Ts`:

```
sigma(tau + T) ~ (s / G) * sqrt(W * Ts)
```

For a brake step of 2 m/s² seen through tick differences (about 0.2 m/s² noise), a one second window and 50 ms sampling: about 22 ms per step, and less with repeats.

**Weakly identifiable:** the split between `tau` and `T`. It needs the shape of the first 100 ms, which is two readings. The driver stores the sum and a coarse split.

**Not identifiable from rest:** steering delay. The steered wheels turn but nothing measurable happens until the car rolls.

## 3. Metric scale

Wheel ticks have no unit. The metre comes from somewhere else.

| Source of the metre | How | Error |
|---|---|---|
| Lidar | Displacement between two scans over a run of length `D` | 0.02 to 0.03 m over `D`: 0.3 % at 10 m |
| Radar | Speed from the radial speeds of stationary clutter | about 2 % per frame, 0.2 % averaged over a run |
| Accelerometer alone | Integrate acceleration over a pulse | 4 to 10 %, **biased** |

The accelerometer bias is physical. When the car accelerates the body pitches, and a pitched accelerometer reads part of gravity as forward acceleration. The scale and the suspension's pitch compliance are confounded. With only wheels and a motion sensor the scale is known to about 10 % and the driver must say so.

## 4. Steering: what is and is not there

At low speed the path curvature is

```
k(u) = tan(delta(u)) / L          and it is measured as      k = w / v
```

`delta` is the road-wheel angle. Per reading, `sigma_k / k = sqrt((sigma_w/w)^2 + (sigma_v/v)^2)`. At 2 m/s and 0.2 rad/s that is 1.5 %, and 0.3 % over one second.

The curve `k(u)` is fully identifiable: gain, offset (the car that pulls to one side), nonlinearity, and where it saturates (the tightest turn).

**Not identifiable: the wheelbase and the steering ratio separately.** Only `tan(delta)/L` appears. A long car with quick steering and a short car with slow steering trace the same paths at low speed.

They separate in exactly two ways:

1. **A wheel sensor on a steered wheel.** A front wheel travels on a larger circle:
   ```
   v_front^2 = (v -/+ w*T/2)^2 + (w*L)^2
   ```
   At 2 m/s and 0.4 rad/s with `L` = 2.7 m the front wheel is 13 % faster than the rear. Sensitivity `dL/dv_front = v_front / (w^2 * L)`, about 5 m per m/s here. A two second arc resolves speed to about 0.02 m/s, so `L` to about 0.1 m per arc.
2. **Cornering hard enough for the tyres to slip sideways.** Then the two axles behave differently (section 6).

With wheel sensors only on the unsteered axle and gentle driving, the wheelbase **stays unknown**. The driver does not need it: `k(u)` predicts the path. It must not use the wheelbase for anything else, in particular not to guess the body length.

**The kinematic centre.** When a rigid body turns without side slip, exactly one line across the car has no sideways velocity: the line of the unsteered axle. Everything the driver locates is located relative to that line. Its position along the car is observable. Its sideways origin is not: shifting the origin by `c` and the reference speed by `w*c` changes nothing. The origin is therefore defined by the wheel sensors themselves (midway between a left and right pair, or the single sensor if there is one).

## 5. Weight

**Not identifiable. Not approximately. Not at all.**

Every force on the car scales with it: the tyres carry `m*g` and their grip is a fraction of that, the equations of motion are `a = F/m`. Multiply the mass, the engine force, the brake force and the yaw inertia by the same factor and every signal in section 0 is unchanged, sample for sample. No on-board motion sensor measures a force.

What is identifiable is what the driver needs:

- acceleration per unit of drive command, at each speed;
- deceleration per unit of brake command;
- a **change** in those: after a load or a trailer the response drops by `m / (m + dm)`. If the actuators are unchanged, the mass **ratio** is observable. The kilograms are not.

So HITCHHIKER never reports a weight. It reports what the pedals do.

## 6. Balance

"Balance" means where the weight sits between the axles, and it suffers from the same problem. Tyre cornering stiffness is, to first order, proportional to the load on the tyre. Then the classic understeer gradient

```
K_us = (W_front / C_front - W_rear / C_rear) / g
```

does not change when weight moves between the axles: each ratio stays the same.

What can be measured, once the tyres work sideways at 0.2 g or more:

- the **rear axle slip per g**, from the sideways velocity that lidar or radar ego-motion sees at the kinematic centre;
- the **understeer gradient**, from how the curvature per unit steering falls with speed squared;
- under braking, **which axle locks first**, which is brake bias against load together.

Those three are what handling depends on. The position of the centre of gravity in metres is not among them and **stays ambiguous**. None of this can be seen at walking speed. It is learned on the road, in corners, later.

## 7. Grip

Grip cannot be known until the tyres are worked.

- Every acceleration `a` achieved without slip proves `mu >= a / g`. That is a lower bound and it is the only thing gentle driving ever gives.
- An upper bound exists only at the moment something slips: a wheel locks (ticks collapse while the car still decelerates slowly), the wheels spin (ticks race ahead of the ground speed), or the car runs wide (yaw rate short of the command).
- **Early evidence without sliding:** at small slip a tyre is a spring. On ice the same pull needs several times the slip. Slip is the difference between the driven wheel's speed and the ground speed from radar or lidar. With `mu` = 0.2 a 1 m/s² pull needs about 4 % slip; on a dry road under 1 %. Ground speed is good to about 0.2 % after averaging, so the difference is visible. This says "the surface changed". It does not give `mu`: the spring rate depends on the tyre.
- Grip is a property of a place. Grip proven in the yard is evidence about the yard.

**Rule that follows:** the driver plans stops with the deceleration it has actually achieved, recently, and not with the deceleration a tyre chart would allow. Speed is unlocked as that evidence grows.

## 8. Where the sensors are

A sensor's mount is six numbers: three for position, three for direction.

### Lidar

| Unknown | Movement | Why | Accuracy |
|---|---|---|---|
| Height | None (standing) | Beams tilted down hit flat ground at `r = h / sin(tilt)` | millimetres from noise; limited by how flat the ground is |
| Pitch, roll | None | Ground hits are nearer on the side the sensor leans to | about 0.1° |
| Yaw | Straight line | The world slides past along the direction of travel | `sigma ~ 0.02 m / D`: 0.2° over 5 m |
| Position along and across the car | **Turning** | See below | about 2 cm after 20 s of turning |

A sensor at `(x, y)` from the kinematic centre moves with velocity

```
[ v - w*y ,  w*x ]        in the car's frame
```

Driving straight (`w = 0`) the position drops out completely. **No amount of straight driving locates a sensor.** That is the reason first contact has to include curves, and the reason the driver plans them: it steers the way that makes `w` large where it is still uncertain.

With sensor velocity known to 0.04 m/s per scan pair and `w` = 0.3 rad/s, one pair gives the position to 0.13 m, forty pairs to 0.02 m.

**Stays ambiguous:** the height of a lidar that has no beam reaching the ground. HITCHHIKER then assumes the height that is worst for seeing a short person.

### Radar

Stationary clutter has radial speed `-(vx*cos(b) + vy*sin(b))` at bearing `b`. Fitting that gives the radar's own velocity vector in its own frame, every frame. Yaw then comes from straight driving and position from turning, exactly as for lidar.

**Stays ambiguous:** radar height. The sensor is flat and the motion is flat. It does not matter for anything the radar measures.

### Motion sensor

| Unknown | Movement | Why |
|---|---|---|
| Tilt (2 of 3 angles) | None | Gravity |
| Heading in the car (3rd angle) | Straight acceleration or braking | The horizontal acceleration points along the car. 0.4° from one firm pulse. |
| Rotation rate bias | None | Mean while standing |
| Position | Turning | Off-centre sensors feel `w^2 * r`. At walking speed that is a few cm/s²: 0.1 to 0.2 m accuracy. Improves with speed squared. |
| Magnetic disturbance of the body | A full turn | The field vector traces a circle whose centre is the disturbance |

**Stays ambiguous:** height of the motion sensor.

### Wheel sensors

Which wheel a sensor is on: left or right from the sign of the speed difference in a turn, steered or unsteered axle from the `(w*L)^2` term of section 4. Ticks per metre from a straight run.

### Microphones

Nothing can be learned in an empty yard: there is no sound source. Direction is learned later, on the road, when a vehicle that is heard is also seen. Until then sound is used without direction.

### The body

**Not identifiable.** No sensor looks at the bodywork. The body is at least the box around the located wheels and sensors and at most the told maximum. See D15.

## 9. Summary

| Unknown | Learnable? | Needs | Stays ambiguous |
|---|---|---|---|
| Channel roles and polarity | Yes | Pulses from rest, then while rolling | Which end is the front |
| Delays | The sum of dead time and lag | One step per channel | The split |
| Metric scale | Yes with lidar or radar | A straight run | Biased by up to 10 % with a motion sensor only |
| Curvature per steering command | Yes | Slow curves | |
| Wheelbase | Only with a sensor on a steered wheel, or hard cornering | Tight slow arcs | Otherwise unknown, and not needed |
| Weight | **No** | | Always. Only the ratio after a change. |
| Balance | **No** | | Always. Axle slip per g and lock order instead. |
| Tyre grip | Lower bound always, value only at the limit | Working the tyres | Until something slips |
| Stopping distance | Yes, for what was tested | Progressive braking | Beyond the tested speed |
| Sensor direction | Yes | Standing, then a straight line | |
| Sensor position | Yes | **Turning** | Height of radar and motion sensor |
| Body outline | **No** | | Bounded by wheels, sensors and the told size |

## 10. Measured in simulation

`PENDING.` Filled by `hh-bench identify` once the estimators exist: for each unknown, the spread of the estimate over many random vehicles, against the analysis above.
