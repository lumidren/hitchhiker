# Prior art

Adapting a driving system to a vehicle it was not built for is active research. So are sensing road users around corners with radar or sound, calibrating sensors against the car, and planning around blind spots. None of that is claimed as new here: what HITCHHIKER contributes is the combination of blind self-discovery of the vehicle, sensor finding, hidden-world reasoning and sensor-loss survival in one open, testable project.

Reading notes:

- Every source was read on 2026-12-25 at the addresses listed under it.
- Numbers are the sources' own reported figures. None was reproduced here.
- Anything that could not be confirmed from a page that was read is marked not verified.
- Sentences about HITCHHIKER describe its design. What is built and measured so far is tracked in the [README](../README.md). All of it is simulation.

## 1. MVAdapt

- Title: *MVAdapt: Zero-Shot Multi-Vehicle Adaptation for End-to-End Autonomous Driving*
- Authors: Haesung Oh, Jaeheung Park
- Year and venue: 2026. arXiv preprint, v1 of 13 April 2026. The arXiv page lists no venue.
- Read at: https://arxiv.org/abs/2604.11854 and https://arxiv.org/html/2604.11854
- Code: https://github.com/hae-sung-oh/MVAdapt (MIT licence)

**What it does.** MVAdapt lets one end-to-end driving model drive many vehicles by feeding it each vehicle's physical properties. A frozen TransFuser++ scene encoder, which reads camera images and lidar, is joined to a small physics encoder through cross-attention before the waypoints are decoded. It is trained on 27 CARLA vehicles and tested on 31 vehicles it never saw. On those it reports a driving score of 63.02, against 28.77 for the same base model without adaptation.

**What it needs or assumes.** The property vector is given, not measured: body dimensions, mass, centre of mass, wheelbase, wheel radius, engine torque curve, maximum engine speed and gear ratios, read from the simulator. The paper treats them as known in advance. It also needs camera images, lidar, a pretrained TransFuser++ and about one million frames of driving data across the training vehicles. All experiments are in CARLA. One extreme vehicle, the Carla Cola Truck, needed fine-tuning on about 37 thousand frames to move its driving score from 30.37 to 61.90. The authors name real vehicles, actuator differences such as steering dynamics and latency, and online adaptation as future work. The paper does not discuss sensors that sit in different places on different vehicles.

**What HITCHHIKER takes from it.** The driver should be an explicit function of the vehicle. HITCHHIKER's planner takes the learned response of the car as an input and has no car built in. The way of reporting is also taken: seen and unseen vehicles apart, and the extreme ones named, not averaged away.

**Where HITCHHIKER differs.** MVAdapt is handed the numbers. HITCHHIKER is handed none and has to find what it can by moving the car. Some of MVAdapt's inputs it can never know: weight in kilograms cannot be observed from on-board motion signals (see [identifiability.md](identifiability.md)). MVAdapt is stronger where real driving is hardest: it perceives the scene from camera images and lidar with a learned network, and it is scored on a public benchmark in a widely used simulator. HITCHHIKER has no camera, no learned model and a simulator of its own. Neither reports a run on a real car.

## 2. DynaDreamer

- Title: *Ego-Dynamics-Augmented World Model for Autonomous Driving with Zero-Shot Cross-Embodiment Adaptation*. The paper names its method DynaDreamer.
- Authors: Zhidong Wang, Jingsong Liang, Zirui Li, Zhan Chen, Han Yu, Chen Lv
- Year and venue: 2026. arXiv preprint, v1 of 15 July 2026, v3 of 13 December 2026. The arXiv page lists no venue.
- Read at: https://arxiv.org/abs/2607.13410 and https://arxiv.org/html/2607.13410

**What it does.** DynaDreamer is a world model for driving whose predictions depend on a learned summary of the ego vehicle's dynamics. The summary is inferred online from the last 15 steps of the vehicle's own motion states and executed actions, by an encoder built around a single-track vehicle model with a learned tyre correction. The driving policy is trained by reinforcement learning inside the model's imagined rollouts. Trained on 17 vehicle variants in CARLA, it is tested without retraining on an unseen bus and an unseen Microlino, with success rates of 0.57 and 0.85 against 0.26 and 0.75 for STORM, the world model it builds on.

**What it needs or assumes.** Training across many vehicles, with reference chassis parameters as a training signal. At deployment it needs neither those parameters nor the identity of the vehicle. Its observation is a semantic bird's-eye-view image with the road map, planned waypoints, the ego vehicle and surrounding vehicles already drawn in, so perception and a map are taken as done. Sensing and actuation interfaces are shared across its vehicles. The authors state that validation is simulation only. They list time-varying parameters such as payload, tyre wear and road friction, and real vehicle logs, as future work.

**What HITCHHIKER takes from it.** Infer the car from a short window of what it just did. Keep a physical model inside the estimator. Keep inferring, so that a changed car shows up as a changed estimate. Decide by rolling futures forward through a model that carries the inferred dynamics. The paper also reports that its absolute parameter estimates on the unseen bus are too high by factors of 1.6 to 3.3, while driving still improves. That fits the identifiability study here: what matters is how the car responds, not its parameters in physical units.

**Where HITCHHIKER differs.** DynaDreamer learns from many vehicles in advance. HITCHHIKER has no training phase and no earlier vehicles. It uses hand-written estimators and picks movements that reveal what is still uncertain. DynaDreamer works through a shared control interface and receives a finished bird's-eye view. HITCHHIKER has to find which channel does what, and where its sensors sit, before it can interpret anything. DynaDreamer is stronger in two ways: it adapts within a short window of normal driving, with no separate learning phase, and a learned model can absorb effects nobody wrote equations for. HITCHHIKER needs time in an empty yard before it may drive. Changes during a drive, such as a load, are future work in the paper. HITCHHIKER attempts them, in its own simulator only.

## 3. openpilot

- Title: openpilot, an open-source driver assistance system, with its car ports in opendbc
- Authors: comma.ai and contributors
- Year and venue: ongoing open-source project. Source read on the `master` branch on 2026-12-25.
- Read at:
  - https://github.com/commaai/openpilot
  - https://raw.githubusercontent.com/commaai/openpilot/master/openpilot/selfdrive/locationd/paramsd.py
  - https://raw.githubusercontent.com/commaai/openpilot/master/openpilot/selfdrive/locationd/torqued.py
  - https://raw.githubusercontent.com/commaai/openpilot/master/openpilot/selfdrive/locationd/lagd.py
  - https://raw.githubusercontent.com/commaai/openpilot/master/openpilot/selfdrive/locationd/calibrationd.py
  - https://github.com/commaai/opendbc
  - https://raw.githubusercontent.com/commaai/opendbc/master/opendbc/car/toyota/values.py
  - https://raw.githubusercontent.com/commaai/opendbc/master/opendbc/car/interfaces.py
- Note: older references give the path `selfdrive/locationd/`. On the date above that path returned 404 and the files were under `openpilot/selfdrive/locationd/`.

**What it does.** openpilot is a driver assistance system that runs on a comma device plugged into a supported production car. While the car is driven, `paramsd.py` runs a Kalman filter over the steering ratio, a tyre stiffness factor, the steering angle offset and road roll, using yaw rate, speed and steering angle. `torqued.py` fits steering torque against lateral acceleration to learn a lateral acceleration factor, an offset and a friction value, and `lagd.py` finds the steering delay by cross-correlating wanted and measured lateral acceleration. `calibrationd.py` learns the pitch and yaw of the device camera against the direction of travel, and its height above the road.

**What it needs or assumes.** A supported car: more than 300 models by the README's count. The car is identified by its ECU firmware versions, the fingerprint, and each supported model has a port in opendbc.

Learned online, with the bound the code enforces:

- Steering ratio: between 0.5 and 2.0 times the port's value.
- Tyre stiffness factor: starts at 1.0, valid from 0.2 to 5.0.
- Steering angle offset: limit of 10 degrees.
- Lateral acceleration factor and friction: within 30 percent and 50 percent of the port's values. The result is flagged for use only on five listed brands with torque steering control.
- Steering delay: starts at the port's value plus 0.2 s, clamped to 0.15 to 0.65 s.
- Camera pitch and yaw: roll is assumed zero, yaw must stay within about 4 degrees, and where the device sits in the car is not estimated.

Supplied per car and not learned:

- Which car it is.
- The CAN messages that read the car's state and command steering, acceleration and braking, and the safety firmware for that brand.
- Wheelbase, centre of gravity position, nominal steering ratio, a tyre stiffness scaling, nominal steering delay and nominal torque values.

Learning runs only where the model holds. Examples: above 1 m/s with less than 45 degrees of steering angle for the parameter filter, above 15 m/s for the torque fit, above 50 mph for the delay. Learned values are cached and restored on the next drive only if the fingerprint is the same.

**What HITCHHIKER takes from it.** A lot. Learn the car while it is driven, with a physical model and a filter. Give every learned value a bound and a validity flag, and stop trusting it when it leaves the bound. Learn only in conditions where the model holds. Find a delay by correlating command and response. openpilot does all of this in real cars, which shows that it is practical.

**Where HITCHHIKER differs.** openpilot starts from a per-car port and refines a few values around known ones. That port is exactly what HITCHHIKER denies itself: no preset, no nominal values, not even which channel steers. Where openpilot restores a cache keyed on the fingerprint, HITCHHIKER has to notice by itself that the vehicle has changed. openpilot is far stronger as a real system. It runs on real roads, sees through cameras with a learned vision model, and its safety firmware is unit-tested and checked against a coding standard. HITCHHIKER is a simulation with no camera and has none of that. openpilot is driver assistance, so a human driver stays in charge. HITCHHIKER simulates driving with nobody to take over, which is a difference in setting, not in ability.

## 4. SensorX2car

- Title: *SensorX2car: Sensors-to-car calibration for autonomous driving in road scenarios*
- Authors: Guohang Yan, Zhaotong Luo, Zhuochun Liu, Yikang Li (Shanghai Artificial Intelligence Laboratory)
- Year and venue: 2023. arXiv preprint, v1 of 18 January 2023, v2 of 18 May 2023. The arXiv page lists no venue. Crossref lists a journal article with a near-identical name by the same four authors plus two more: *SensorX2Vehicle: Online Sensors-to-Vehicle Rotation Calibration Methods in Road Scenarios*, IEEE Robotics and Automation Letters 9(4), pages 3775-3782, 2024, DOI 10.1109/LRA.2024.3371261. That it is the journal version of this preprint is likely but not verified.
- Read at: https://arxiv.org/abs/2301.07279 and https://arxiv.org/html/2301.07279
- Code: https://github.com/OpenCalib/SensorX2car
- Crossref record: https://api.crossref.org/works/10.1109/LRA.2024.3371261

**What it does.** SensorX2car is an open-source toolbox that finds how each sensor is rotated against the car body, without calibration targets, from ordinary driving. For a camera, a network predicts the vanishing point and the horizon line, which give roll, pitch and yaw. For a lidar, fitting the ground plane gives roll, pitch and height, and comparing its direction of travel with its forward axis gives yaw. For GNSS/INS and radar it finds yaw only, the radar's from the speeds it measures on stationary objects compared with the vehicle speed.

**What it needs or assumes.** Mostly straight driving on a flat road. Sharp turns, slopes and slow stretches are filtered out. The car's heading must equal its direction of travel. Camera intrinsics must be known. The radar method needs the vehicle speed from another source and mostly static surroundings. Only rotation is estimated, plus lidar height: the authors say they ignore translation. Tests use real data (KITTI images and the authors' own lidar, GNSS/INS and radar recordings) and CARLA for radar. The real data has no ground truth, so results are judged by how stable the estimate is from one stretch of road to the next.

**What HITCHHIKER takes from it.** Its cues for direction are these cues. Flat ground under a lidar gives pitch, roll and height while standing. Driving straight gives yaw. Stationary clutter gives a radar its own velocity vector, and from that its yaw.

**Where HITCHHIKER differs.** SensorX2car stops at rotation. HITCHHIKER also wants each sensor's position along and across the car. Straight driving cannot give that, so it plans curves to reveal it. SensorX2car uses whatever driving happens. HITCHHIKER picks movements for what is still uncertain. SensorX2car is stronger on evidence: it works on real sensors and real roads, and it includes a camera method. HITCHHIKER's sensor finding has only met simulated sensors with simple noise. It has no camera and no GNSS.

## 5. Hearing vehicles around corners (TU Delft)

- Title: *Hearing What You Cannot See: Acoustic Vehicle Detection Around Corners*
- Authors: Yannick Schulz, Avinash Kini Mattar, Thomas M. Hehn, Julian F. P. Kooij (Intelligent Vehicles Group, TU Delft)
- Year and venue: IEEE Robotics and Automation Letters, 2021, DOI 10.1109/LRA.2021.3062254. arXiv v1 of 30 July 2020.
- Read at: https://arxiv.org/abs/2007.15739. Full text read at https://ar5iv.labs.arxiv.org/html/2007.15739 because the PDF did not come through the reading tool as text.
- Code and data: https://github.com/tudelft-iv/occluded_vehicle_acoustic_detection

**What it does.** A roof-mounted array of 56 microphones on a research car listens for vehicles approaching behind blind corners. Direction-of-arrival features (SRP-PHAT) from one second of sound go into a linear SVM with four classes: left, front, right, none. On real recordings at five T-junctions in Delft it reports 0.92 accuracy with the ego car standing and 0.84 while driving within one type of environment. It reaches the accuracy of a camera-based detector more than one second earlier.

**What it needs or assumes.** A 56-microphone array. Walls that carry the sound around the corner. Labelled recordings from the same type of environment: the authors report that the classifier did not perform reliably in environment types it was not trained on, with accuracies from 0.53 to 0.79 across types. The hidden road users in the experiments are approaching vehicles, mostly one car. Hidden pedestrians and cyclists are not part of the evaluation. No map and no model of the scene geometry is used.

**What HITCHHIKER takes from it.** Sound gets around a corner before sight does, and even a coarse direction says which blind spot to worry about. The weak transfer between environments is taken as a rule: sound may raise caution at once, but silence may lower it only to a floor.

**Where HITCHHIKER differs.** The paper is a measured detector on real streets with real cars. HITCHHIKER has a simulated microphone pair, a simple sound model and no trained classifier. Sound is one input to a caution value per blind spot, next to radar echoes. It is not a detector on its own. A person standing quietly behind a van makes no sound, which is why silence never clears a blind spot. HITCHHIKER has not heard a real recording, so none of the paper's accuracy carries over to it.

## 6. Seeing around street corners with radar (Scheiner et al.)

- Title: *Seeing Around Street Corners: Non-Line-of-Sight Detection and Tracking In-the-Wild Using Doppler Radar*
- Authors: Nicolas Scheiner, Florian Kraus, Fangyin Wei, et al. (eleven authors)
- Year and venue: CVPR 2020, pages 2068-2077. arXiv v1 of 13 December 2019.
- Read at: https://arxiv.org/abs/1912.06613. Full text read at https://ar5iv.labs.arxiv.org/html/1912.06613 because the PDF did not come through the reading tool as text.
- The arXiv id matches the paper this entry was meant to cite.

**What it does.** A prototype 76 to 77 GHz Doppler radar detects and tracks pedestrians and cyclists hidden behind a corner, using signals that bounce off a relay surface such as a parked car, a house wall or a guard rail. A lidar measures that surface, and a detection that seems to lie behind it is reflected back across it to where the hidden road user really is. A neural network does the detection and tracking on the bird's-eye-view radar point cloud. On 100 real sequences in 21 scenarios the paper reports a mean box-centre error of 0.12 m for its tracking model.

**What it needs or assumes.** A relay surface that is flat and large against the wavelength: the paper uses wall segments of at least 1 m. A second sensor, here lidar, to measure that surface. A hidden road user that moves: Doppler processing suppresses static returns, and the paper does not address hidden objects that stand still. Labelled training data, gathered with a GNSS and IMU unit carried by the hidden person. A radar with fine range, angle and velocity resolution.

**What HITCHHIKER takes from it.** The geometry. A flat surface seen by lidar is treated as a mirror for radar. A moving return that appears behind it is evidence of something on the hidden side, at the mirrored place.

**Where HITCHHIKER differs.** Scheiner et al. built and measured this on real hardware in real streets, with a learned detector and tracker. HITCHHIKER's echoes are simulated with a simple bounce model, and it has no learned detector. It does not try to box or classify the hidden road user. It uses the mirrored echo as evidence that raises caution for that blind spot and feeds the planner. Real multipath is far messier than the simulator's, so nothing measured in HITCHHIKER says how it would do with a real radar.

## 7. Radar for pedestrians behind parked vehicles (Kim et al.)

- Title: *Radar-Based NLoS Pedestrian Localization for Darting-Out Scenarios Near Parked Vehicles with Camera-Assisted Point Cloud Interpretation*
- Authors: Hee-Yeun Kim, Byeonggyu Park, Byonghyok Choi, et al. (nine authors; Seoul National University, Samsung Electro-Mechanics, Chungnam National University, Ajou University)
- Year and venue: 2025. Accepted to IROS 2025 according to the comments field of the arXiv page. arXiv v1 of 6 August 2025.
- Read at: https://arxiv.org/abs/2508.04033 and https://arxiv.org/html/2508.04033
- The arXiv id matches the topic this entry was meant to cite.

**What it does.** It locates a pedestrian who is about to step out from between parked vehicles, before a camera can see them. Learned image models (YOLOv8 and Depth Anything V2) find the parked vehicles and their depth in a camera image, and static radar points refine the vehicle outlines. Moving radar points are then ray-traced and mirrored across those outlines to recover where the pedestrian is. In real outdoor tests with two parked vehicles, the single-pedestrian scenario shows detection 1.4 s before the pedestrian appears in the camera image.

**What it needs or assumes.** A millimetre-wave corner radar and a fisheye camera. Learned segmentation and depth models. A parked vehicle to act as the reflector, and a gap the signal can pass through. Reflecting surfaces modelled as straight lines, and vehicles of standard size. The authors name two limits: the range is set by the gap between the parked vehicles, and pedestrians in plain view cause ghost targets. The tests cover three scenarios at one purpose-built site.

**What HITCHHIKER takes from it.** The demo's child behind a parked van is this paper's scenario. The idea taken is that the parked vehicle is both the thing that hides the person and the mirror that can reveal them. One sensor finds the mirror, and the radar uses it.

**Where HITCHHIKER differs.** Kim et al. find the reflectors with a camera and learned image models. HITCHHIKER has no camera and takes the reflector shape from lidar ranges. They test on real radar data with a real pedestrian. HITCHHIKER has only its simulator. They produce a position. HITCHHIKER produces a caution value and a driving decision, which is a different output, not a better one.

## 8. Frenetix-Occlusion (TU Munich)

- Title: *Overcoming Blind Spots: Occlusion Considerations for Improved Autonomous Driving Safety*
- Authors: Korbinian Moller, Rainer Trauth, Johannes Betz (Technical University of Munich)
- Year and venue: 2024 IEEE Intelligent Vehicles Symposium (IV), pages 819-826, DOI 10.1109/IV55156.2024.10588481, taken from the Crossref record. arXiv v1 of 2 February 2024.
- Read at: https://arxiv.org/abs/2402.01507 and https://arxiv.org/html/2402.01507
- Code: https://github.com/TUM-AVS/Frenetix-Occlusion (LGPL-3.0)
- Crossref record: https://api.crossref.org/works/10.1109/IV55156.2024.10588481

**What it does.** The module works out which parts of the road the ego sensors cannot see, places phantom agents (pedestrians, cyclists, vehicles) where a real one could be hidden, and predicts their motion at constant velocity. Every candidate trajectory of a sampling-based planner is then scored against them with criticality metrics: time to collision, distance of closest encounter, collision probability, harm and risk, and a brake threat number. A trajectory that crosses any threshold is invalid. In a CommonRoad simulation scenario the run without limits hits a cyclist who emerges from behind a car, and the run with a limit slows earlier and avoids the collision.

**What it needs or assumes.** A lanelet map of the road network. The map decides where hidden road users could be and how they would move. A reference path, the ego state, and the ego vehicle's length, width, wheelbase and sensor range as given inputs. A sensor model with known coverage. Simulation only. The authors say the thresholds do not hold for every traffic situation and that the computation is heavy: about 110 ms per timestep in the median to predict phantom vehicles.

**What HITCHHIKER takes from it.** The core of its hidden-world reasoning: compute what cannot be seen, assume a road user could be there, test every candidate path against that, and discard the paths that fail. Scoring sampled trajectories one by one against a validity test is also the shape of this planner.

**Where HITCHHIKER differs.** Frenetix-Occlusion has a map, a known vehicle and a known sensor. HITCHHIKER has none of the three. Its hidden area is whatever its own range sensors have not seen, with no lanes to say where a hidden road user would be or which way it would go. Its vehicle response and sensor mounts are its own estimates, and the hidden area grows when a sensor is lost. It adds radar echoes and sound as evidence that scales caution. Frenetix-Occlusion is stronger in rigour and comparability: established criticality metrics, a harm model, a public scenario framework and a peer-reviewed paper. HITCHHIKER uses one simpler test: can it still stop before something leaving the blind spot at an assumed speed reaches its path. It runs that in a simulator of its own, which makes its numbers harder to compare with anyone else's.

## 9. Waabi: the Waabi Driver on a different truck

- Title: *Waabi crosses the next frontier of generalization, unlocking truly scalable AVs*
- Author: Waabi (company blog post, not a paper)
- Date: June 26, 2026
- Read at: https://waabi.ai/insights/waabi-crosses-the-next-frontier-of-generalization-unlocking-truly-scalable-avs
- Also read:
  - *Waabi and Volvo demonstrate the future of autonomous trucking at NVIDIA GTC*, Waabi, October 28, 2025, https://waabi.ai/insights/waabi-and-volvo-demonstrate-the-future-of-autonomous-trucking. It announces that the Waabi Driver has been integrated with the Volvo VNL Autonomous. It makes no claim about data or retraining.
  - *Built to generalize. Proven on I-35.*, Waabi, September 22, 2026, https://waabi.ai/insights/built-to-generalize-proven-on-i-35. It repeats the vehicle claim and adds a similar claim about a route.
  - Secondary coverage: FreightWaves, July 15, 2026, https://www.freightwaves.com/news/autonomous-truck-generalization

**What it does** (as claimed by the company). Waabi states that the Waabi Driver was placed on a Volvo VNL Autonomous and drove it on highways and surface streets "without requiring new real-world data, simulation data, or fine-tuning". An image caption says the system had been trained to drive a Peterbilt 579, and adds engineering to the list of things not required. The caption describes the Volvo as a different platform with different sensors, control system and physical characteristics. A statement from Volvo Autonomous Solutions in the post places the testing on public roads.

**What it needs or assumes.** The post does not say. It gives no distances, no number of runs, no dates for the drives and no metrics. It does not say whether a safety driver was on board. It does not describe the method, and it does not say how the Volvo truck's sensor calibration, vehicle model and control interface were provided. The 2025 post describes the Volvo VNL Autonomous as having backup systems for braking, steering and communication. A technical paper or an independent test of this result was not found: not verified.

**What HITCHHIKER takes from it.** The goal: one driver, moved to a body with different sensors and controls, working without retraining. It is a sign from industry that the question matters. No method could be taken, because the post gives none.

**Where HITCHHIKER differs.** Waabi reports real trucks on public roads. HITCHHIKER is a simulation and claims nothing comparable. What it offers is that its claims can be checked: code, simulator and tests are in the repository, and a test fails if a per-car preset or a stored map appears in the driving code. Its starting point is also stated exactly: unknown control channels, unknown sensor mounts, four things told. The post does not say what the Waabi Driver was given about the Volvo truck, so the two cannot be compared on that point.

## What is and is not claimed

| Ingredient | Closest prior work | What this project adds |
|---|---|---|
| Blind vehicle self-discovery | openpilot learns steering ratio, tyre stiffness, torque response and delay online, inside a per-car port. DynaDreamer infers a dynamics summary online after training on other vehicles. MVAdapt drives unseen vehicles from a given parameter vector. Waabi reports a truck-to-truck transfer. | No port, no parameter vector, no training on other vehicles. Channel roles and the car's response are found by small test movements. Simulation only. It says what it cannot learn: weight, balance, body outline. |
| Sensor finding | SensorX2car finds sensor rotation, and lidar height, from ordinary driving on real data. openpilot learns the pitch and yaw of its camera. | Position as well as direction, by planning turns that reveal it. Simulated lidar, radar, motion and wheel sensors only. No camera. |
| Hidden-world reasoning with radar and sound evidence | Frenetix-Occlusion plans against phantom agents in occluded map areas. Scheiner et al. and Kim et al. locate hidden road users with radar. Schulz et al. hear hidden vehicles. | The same reasoning without a map, with simulated echoes and sound folded into one caution value per blind spot. How that evidence would hold up on real sensors is unknown here. The cited works measured theirs. |
| Sensor-loss survival | None of the nine sources is mainly about this. Closest in what was read: openpilot's validity flags on learned values and inputs, and the backup systems of the Volvo VNL Autonomous. Fault-tolerant driving is an established field that this file does not survey. | A plain rule set, in simulation only. Each lost sensor enlarges the blind area and lowers the speed, and the car stops when it can no longer show a safe stop. No claim against any safety standard. |
| All four together, open and testable | Each source covers one ingredient, usually with real hardware or a richer simulator. None of the nine publishes all four in one runnable project. That is a statement about these nine sources, not about the field. Closed systems may well contain all four. | One small repository where the four meet and can be re-run: its own simulator, a sealed test, and a test against presets and stored maps. |

Limits that apply to every row:

- Simulation only. Nothing here has run on a real car.
- No camera. HITCHHIKER recognises nothing in images. MVAdapt, openpilot and Kim et al. all work from camera images.
- Never for use on public roads.
- Next real step: a 1:10 car in a closed indoor area.
