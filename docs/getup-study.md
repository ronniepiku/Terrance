# Get-up study (19 Dec 2026)

Script: `sim/getup_study.py`. Output: `results/getup_study.txt`. Model: current `sim/terrance.xml` (9.347 kg, Rev A.2-lite).

## Method
For each key pose of a get-up (sitting, hands and knees, kneeling, squats, prone push-up) the script finds a left/right-symmetric joint configuration that puts the chosen contacts (heel, toe, knee, thigh, hand, seat) on the floor, starting from a seed pose and respecting joint limits. It then solves a linear programme for the vertical contact forces that balance the robot and minimise the largest joint torque as a fraction of its peak rating.

Quasi-static: no inertia, no friction limits, no self-collision check, and nothing about moving between poses. A pose that passes can still fail when moving (about 2x torque). The solver chose the poses from seeds, so a stiffer or lower pose may exist that it did not try.

## Results (fraction of peak rating of the worst joint)
| Pose | Worst joint | Fraction of peak |
|---|---|---|
| Stand (reference) | ankle | 8% |
| Deep squat, feet only | knee 3.4 N·m | 20% |
| Squat, hands on the floor | knee | 12% |
| Kneeling upright | knee 5.1 N·m | 30% |
| Hands and knees | shoulder 0.7 N·m | 25% |
| Sitting, hands behind | hip pitch 2.6 N·m | 15% |
| Prone, push up on hands, thighs and toes down | shoulder 0.9 N·m | 32% |
| Prone, push up on hands, thighs and knees down | shoulder 1.9 N·m, elbow 1.5 N·m | **64%** |
| FIX: prone, knees tucked under the chest first (child's pose), chest 140 mm up | hip pitch 2.5 N·m; shoulder 0.2 N·m (5%) | 15% |
| ROLL: on the back, sitting up without arms, trunk 80 deg back, feet drawn up | knee 8.0 N·m; shoulder 0.5 N·m (16%) | 47% |

## Reading
1. **The legs are not the problem for getting up.** Every leg pose is at 30% of peak or less, with the direct-drive RS-02 knees and hips. No leg upgrade or leg-length change is needed for this.
2. **The arms are.** Lifting the torso off the floor on the hands (the first phase from lying face down) costs the shoulders 1.9 N·m, 64% of the 2.9 N·m Feetech peak. With the roughly 2x needed while moving it is at or over the limit, and the continuous rating is much lower. This is the pose that decides whether the STS3215 shoulders are enough.
3. Sitting up and getting on hands and knees look easier (15% and 25%), but those are static poses; the transitions between them are not tested here.

## Shoulder fix (19 Dec 2026)
The 64% pose is a push-up with the hands ahead of the shoulders and the knees trailing: the arms lift the torso. Two get-up routes avoid it, and both put the work on the legs:
1. **Face down: tuck the knees under the chest first** (hip and knee flexion while lying flat), then rise through hands-and-knees to kneeling. In the tucked pose the centre of mass sits over the knees, the hands only steady it: shoulders 5% of peak, hips 15%.
2. **Face up: sit up with the hips**, feet drawn up as an anchor, arms reaching forward as a counterweight: shoulders 16%, knees 47% (RS-02 direct). Then roll forward over the feet into the squat (12-20%) and stand. A fall onto the back can use this directly; a fall onto the front can roll over first or use route 1.

So the fix is the get-up motion, not the hardware: keep the STS3215 shoulders and train the get-up policy with these routes (reward or reference motions that keep the hands under the shoulders).

Hardware fallback if the dynamic test still overloads the shoulders: Feetech STS3250 (4.9 N·m stall, 1.57 N·m rated, 74.5 g, 45.2 x 24.7 x 35 mm, same bus and protocol; EUR 103.95 at openelab, 18 Dec 2026) at shoulder pitch only, 2 servos. Cheaper and lighter than EduLite 05 at the shoulders, which also needs a 36 V supply into the arms.

## Next
Dynamic check of routes 1 and 2 in MuJoCo with the servo limits (2.9 N·m peak, speed limited), as a get-up policy or scripted keyframes, before the proportions freeze.
