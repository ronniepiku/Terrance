# Gate 1: single-leg step-up, quasi-static

Model: `sim/terrance.xml` (10.231 kg, CoM 372 mm). Script: `sim/stair_study.py`. Data: `results/stair_200mm.csv`, plot `results/stair_torques.png`.

Setup: left foot flat on the step, carrying the whole robot; trunk upright; centre of mass kept over the middle of the sole; right leg held lifted (hip -26 deg, knee 63 deg). The pelvis is raised from a deep crouch to a straight leg and the joint torques needed to hold each pose are read from the model. No inertia, so real torques while moving are higher (the scope document says about double).

## Results

| Joint | Peak static torque (N·m) | x2 moving | Joint-side peak rating | Continuous rating | Verdict |
|---|---|---|---|---|---|
| Knee (RS-02, 2:1) | 8.0 at the lowest usable pose (11.3 if the ankle limit were ignored and the crouch went deeper) | 16 | 34 | 12 | Inside peak. Over continuous when moving: thermal limit on a long staircase |
| Hip roll (EduLite 05, 2:1) | 5.5, constant | 11 | 12 | 3.6 | **Weakest joint**: needs 92% of its peak when moving and 150% of its continuous rating even standing still on one leg |
| Ankle pitch (EduLite 05, 2:1) | 1.5 | 2.9 | 12 | 3.6 | Fine |
| Hip pitch (RS-02, 2:1) | 0.4 | 0.8 | 34 | 12 | Fine: the force line passes almost through the hip |
| Hip yaw, ankle roll | ~0 | ~0 | 6 | 1.8 | Fine |

Continuous ratings are the datasheet values times the 2:1 ratio where there is one; efficiency losses are ignored.

## Findings

1. **Hip roll torque is weight times hip spacing**: 100.4 N x 55 mm = 5.5 N·m on every step, at any riser and any foot position. The 110 mm hip spacing (already flagged as the tightest packaging) therefore sets the hip roll load. Narrower hips cut it in proportion; wider hips raise it.
2. **The 40 degree ankle dorsiflexion limit stops deep crouches on the step.** With the foot flat, the pelvis cannot go lower than 325 mm above the step sole. Below that the ankle limit is exceeded (and below 245 mm the 20 degree hip adduction limit too). The single-leg phase therefore covers only the top 70 mm (325 to 395 mm) of pelvis travel.
3. **Consequence for a 200 mm riser:** the standing pelvis is 400 mm above the lower floor, so on the step it would sit at 200 mm above the sole. At least 125 mm of the rise must happen while both feet are loaded, or with the heel lifting, before this phase starts. That is a gait-design matter for the Gate 1 controller; it is not covered by this static study.
4. **Knee**: 8 N·m static at the lowest usable pose (325 mm), falling to zero as the leg straightens. A deeper crouch would give the scope document's 11 N·m, but the ankle limit prevents it. With 2x for motion the knee is inside the 34 N·m peak but above the 12 N·m continuous rating, so expect thermal limits on long staircases.

## Not covered
Dynamics, impact on landing, double support torque sharing, foot lateral stability margin, and the real gear efficiency. Those need the policy or a scripted gait.

## Follow-up: hip spacing and climbing with the hands

### Hip spacing (`sim/hip_spacing_sweep.py`, `results/hip_spacing_sweep.txt`)
Hip roll torque in single-leg stance is linear in the half-spacing h: about 100.4 N x h. The knee is unchanged.

| h (mm) | Hip roll static (N·m) | Moving, about 2x | vs 12 N·m peak | vs 3.6 N·m continuous |
|---|---|---|---|---|
| 35 | 3.5 | 7.0 | 58% | 98% |
| 45 | 4.5 | 9.0 | 75% | 126% |
| 55 (current) | 5.5 | 11.0 | 92% | 153% |
| 65 | 6.5 | 13.0 | 109% | 181% |

Narrowing to 35 mm brings the continuous load to the rating, but it is not free: the RS-02 hip pitch actuators are 45.5 mm thick and the hip roll and yaw EduLite 05s must fit around them. Whether 35 to 45 mm fits is a Stage 5 packaging question with the real STEP models; this study does not check it.

### Four-limb climb (`sim/contact_study.py`, `results/contact_study.csv`)
Contact-force model: friction pyramids under each sole corner and each hand (mu 0.6 feet, 0.5 hands), solved as a linear programme that minimises the largest joint torque as a fraction of its peak rating (t*; below 1 is inside rating). The pelvis position, trunk pitch (0 to 75 deg) and hand position are searched. Riser 200 mm, step edge at 200 mm, left foot flat on the step, quasi-static, contact forces only (no collision check of the body against the step).

| Phase | Pelvis height (mm above lower floor) | Feasible? | Worst joint load t* | Hands carry |
|---|---|---|---|---|
| D: both feet on floor, hands on step | 300 to 375 | yes | 0.10 to 0.12 | 0 to 20% |
| C: left foot on step, right on floor, hands on step | 350 to 375 | yes | 0.10 to 0.14 | 0 to 4% |
| B: left foot on step, right leg lifted, hands on step | 375 to 400 | yes | 0.26 (375), 0.17 (400) | 23% to 50% |
| A: left foot on step, right leg lifted, no hands | 425 | yes, only with 40 deg trunk lean | 0.59 | 0% |
| A: same, no hands | 450 and above | yes, 20 deg lean | 0.42 (hip roll) | 0% |
| A: same, no hands | 400 and below | **no** (ankle limit) | n/a | n/a |

Reading: legs alone cannot lift the pelvis from standing height (400 mm) while the foot is on the step. With both hands on the step, the 375 to 400 mm gap is bridged: the arms take up to half the weight at a shoulder load of about 0.17 of the servo rating. A sequence D, C, B, A therefore exists on paper with no joint over its peak rating. Pelvis heights between the sampled values (for example 410 and 435 mm) and the transitions between phases still need checking in a dynamic simulation.

Limits of this model: the hands only reach the step while the pelvis is at or below about 400 mm (arm reach 285 mm); the trunk leans up to 40 deg near the step edge, so body-to-step collisions must be checked in CAD; hand grip is assumed (friction contact on the step top, no finger model); the Feetech servos are rated 2.9 N·m peak and their continuous rating is lower, so loads over about 0.3 of rating need a thermal check on a long staircase.

## Follow-up: can the legs step onto a 200 mm riser at all? (`sim/leg_length_sweep.py`, `sim/stair_climb.py`)
I tried to execute the climb in a dynamic simulation (`sim/stair_climb.py`: a 200 mm step in the model, waypoint-driven position control, contacts and torque limits on). The reach, lean and weight-shift phases run. The robot falls at the left foot lift, and the inverse kinematics shows why: **no foot-lift path onto a 200 mm riser exists inside the joint ranges with 160 mm thigh and shank.** To put the foot on the step, the ankle has to rise 150 mm above its resting height while staying clear of the step edge. The hip is at most 400 mm above the floor and the leg folds only to 145 deg at the knee and 125 deg at the hip, so there is no pose that gets the foot there.

`leg_length_sweep.py` finds, for each leg length, the largest riser with a collision-free foot path (3 cm margin over the edge, right foot flat on the floor, no hands, pelvis pose and trunk pitch searched):

| Thigh = shank | Standing pelvis | Largest riser (kinematic) |
|---|---|---|
| 160 mm (now) | 400 mm | **150 mm** |
| 180 mm | 440 mm | 190 mm |
| 200 mm | 480 mm | 230 mm |
| 220 mm | 520 mm | 270 mm |

Reading: about 190 mm of thigh and shank would be needed for the 200 mm design riser, and about 200 mm for the 220 mm stretch riser. Longer legs raise mass and torque (knee torque grows with the lever arm and the extra weight), so the study must be rerun with the changed model before choosing. Options that avoid longer legs: more knee and hip flexion in the actuator packaging, a shorter foot (the toe is the first thing to hit the edge), a smaller design riser, or a gait that does not lift a foot onto the step (for example a knee-and-hands crawl). Kinematic limits only: balance, torque and the body-to-step clearance are not covered, and the path points are coarse.

Dynamic observation from the phases that did run: with both hands on the step at pelvis 375 mm, the left shoulder pitch reached about 60% of its 2.9 N·m peak. The static contact model predicted far less (0.10 to 0.26), because the position-controlled arms in the simulation carry more than the optimal share. Arm loads need a force-sharing controller, not just stiff joints.

## Follow-up: 190 mm thigh and shank (`results/stair_200mm_L190.csv`, `results/leg_length_sweep_fine.txt`)
The converter can now rebuild the model with other thigh and shank lengths (from Python: `convert(urdf, out, thigh_mm=190, shank_mm=190)`). Leg link masses are raised by 1 g per mm of extension (an assumption), their centres of mass and box inertias are rescaled, and the standing height becomes 460 mm.

| | 160 mm legs (now) | 190 mm legs |
|---|---|---|
| Largest riser with a foot-lift path | 150 mm | **210 mm** (180 mm at 175, 230 mm at 200) |
| Robot mass | 10.23 kg | 10.35 kg |
| Centre of mass height | 372 mm | 419 mm |
| Foot-flat single-leg band (pelvis above the step sole) | 325 to 395 mm | 365 to 455 mm |
| Knee static peak in the band | 8.0 N·m | **10.2 N·m** (about 20 N·m moving, over the 12 N·m continuous rating, under the 34 N·m peak) |
| Hip roll static | 5.5 N·m | 5.6 N·m |
| Hip pitch, ankle pitch static | 0.4, 1.5 N·m | 0.5, 1.5 N·m |

Reading: 190 mm legs clear the 200 mm design riser with 10 mm to spare but not the 220 mm stretch riser (that needs about 200 mm). The cost is small in mass (+0.12 kg, on top of the 1.2 kg already over the 9 kg limit), a higher centre of mass (47 mm), and a knee that sits closer to its limits: 10.2 N·m static, so the 12 N·m continuous rating is exceeded sooner and in more of the climb. The hip roll problem does not go away. The foot-lift check is kinematic only: balance, torque while moving and clearance of the body against the step still have to be tested dynamically.
