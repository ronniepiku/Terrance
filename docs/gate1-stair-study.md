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
