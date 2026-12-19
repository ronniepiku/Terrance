# Weight, cost and height after dropping stairs (19 Dec 2026)

Decision (Ronald, 19 Dec 2026): stair climbing becomes a future goal. The robot should stay small and light enough to carry up stairs, saving weight and cost; height may be cut.

Script: `sim/lite_study.py`. Result: `results/lite_study.txt`. Quasi-static single-leg stance on flat ground (whole weight on one foot, centre of mass over the sole), from `sim/stair_study.py` with riser 0. The Rev A.1 row reproduces the earlier step-up study (hip roll 5.5 N·m, knee 8.0 N·m, lowest pelvis 325 mm), which checks the method.

## Results

| Variant | Mass (kg) | CoM (mm) | Height (mm) | Hip roll static (rated cont.) | Knee, walking crouch | Knee, lowest crouch | Knee rating cont./peak |
|---|---|---|---|---|---|---|---|
| Rev A.1 as modelled | 10.23 | 372 | 730 | 5.52 (3.6) | 4.03 | 7.98 | 12 / 34 (2:1 belt) |
| L: lighter, direct-drive RS-02 at hip roll, hip pitch, knee | 9.62 | 365 | 730 | 5.19 (6.0) | 3.75 | 7.70 | 6 / 17 |
| LB: L + 18650 battery | 9.35 | 363 | 730 | 5.04 (6.0) | 3.63 | 7.46 | 6 / 17 |
| LB140: LB + legs 140/140 | 9.35 | 329 | 690 | 5.04 (6.0) | 3.23 | 6.29 | 6 / 17 |

Torques in N·m, static. "Walking crouch" is the knee at about 40 degrees (the RL default pose). "Lowest crouch" is the deepest foot-flat single-leg pose inside the joint limits; in double support each knee carries about half.

## What the numbers say

1. **Without stairs the 2:1 belts on hip pitch and knee are not needed.** Walking needs about 3.8 N·m static at the knee, 63% of the RS-02's 6 N·m continuous rating with no belt; motion peaks (about 2x) stay under its 17 N·m peak. Dropping the belts saves mass, parts and backlash.
2. **Hip roll on a direct RS-02 fixes the over-rating found in the 8 Dec review.** 5.2 N·m static is 87% of 6 N·m continuous, and single support lasts only part of each step. The EduLite 05 with 2:1 is at 144-153%.
3. **Cutting the legs by 40 mm saves almost no mass** (the actuators do not change) and cuts knee torque by about 14%. The knee already has margin, so a height cut is not needed for torque. It would cost stride length and kerb/lawn clearance.
4. **9 kg (R10) is still not reached.** The best realistic variant is about 9.35 kg.

## Mass changes assumed (per link, in `LITE`)

| Change | kg |
|---|---|
| Hip roll: RS-02 direct (0.380) replaces EduLite 05 + 2:1 belt (0.322), x2 | +0.116 |
| Hip pitch belt stage removed, x2 | -0.180 |
| Knee: RS-02 at the knee or 1:1 pushrod instead of 2:1 belt, x2 | -0.100 |
| Shells 2 mm to 1.2 mm ribbed PETG (pelvis, torso, head, flap) | -0.380 |
| Down-facing depth camera deferred | -0.070 |
| Optional: 10S1P 18650 pack (~100 Wh) instead of 21700 (~180 Wh) | -0.270 |

Estimates, not weighed parts. Moving the knee actuator to the knee raises leg swing inertia; this study does not model that.

## Prices checked (openelab.io, 18 Dec 2026, incl. VAT)
RS-02 EUR 166.95, EduLite 05 EUR 79.95, RS-00 EUR 139.95 (14 N·m peak, 5 N·m rated, 310 g).

## Not covered
Dynamics, getting up from the floor, packaging of a direct-drive RS-02 at hip roll inside the 110 mm hip spacing (78.5 mm diameter each, about 31 mm gap at the centreline), thermal behaviour.

## Applied (19 Dec 2026, Ronald: "apply all")
All four changes are now in the model: `freecad/set_masses.FCMacro` (masses, efforts 17 N·m at hip roll, hip pitch, knee), `urdf/Terrance.urdf` (same masses, inertia scaled with mass, efforts), `urdf/joints_projectframe.csv` (hip roll actuator RS-02), `sim/terrance.xml` and `sim/rl/terrance_walk/xmls/terrance_walk.xml` rebuilt. `sim/lite_study.py` now rebuilds Rev A.1 from the current model by undoing the changes; its results are unchanged. `sim/stair_study.py` ratings updated to direct drive.

Side effects: `urdf_to_mjcf.py` picks position gains from effort, so hip pitch and knee go from kp 300 to 100. The standing push test now survives 40/28/44/44 N (forward/back/left/right) for 0.1 s, against 46/30/48/48 before.
