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

## Reading
1. **The legs are not the problem for getting up.** Every leg pose is at 30% of peak or less, with the direct-drive RS-02 knees and hips. No leg upgrade or leg-length change is needed for this.
2. **The arms are.** Lifting the torso off the floor on the hands (the first phase from lying face down) costs the shoulders 1.9 N·m, 64% of the 2.9 N·m Feetech peak. With the roughly 2x needed while moving it is at or over the limit, and the continuous rating is much lower. This is the pose that decides whether the STS3215 shoulders are enough.
3. Sitting up and getting on hands and knees look easier (15% and 25%), but those are static poses; the transitions between them are not tested here.

## Next
Dynamic test of the prone push-up in MuJoCo with the real servo limits (peak 2.9 N·m, speed limited), or a bench test of one shoulder servo holding 2 N·m. If the shoulders fail, the cheap fixes are EduLite 05 at shoulder pitch (+~£200 as the scope doc risk register already says) or getting up by rolling onto the back first.
