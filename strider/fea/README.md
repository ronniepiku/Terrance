# Strider stress test, 27 and 28 December 2026

Report: https://claude.ai/artifact/QyTi5A1afagaiF3qNtEqmv

| File | What it is |
| --- | --- |
| `results_full_build.csv` | **The results for the complete robot.** Lowest safety factor of every part in every load case: dry, in 60 °C sun, and soaked at 35 °C, with the place in the part's own frame |
| `results.csv` | The first round, for the robot before the full build |
| `new_parts/*.step` | Six parts that the first round made stronger. The same parts are in `../cad/step/` under their old names |
| `before_after.png`, `large_parts.png` | Pictures from the first round |
| `before/` | The README, the folder `cad/` and the zip file as they were before the first round |

A safety factor is strength divided by stress. Below 1 the part can crack. The numbers are good to about ±20 %. The plastic within
1.5 mm of a screw is left out, because the model can't judge it.

**In short:** on stairs with up to 4 kg every part has at least 2.5 times the strength it needs, and 2.0 times in the sun. In a
stumble or an emergency kneel every part holds when dry (1.1 or more). At 60 °C the pelvis drops to 0.9 and a PETG chest to
0.8, or 0.6 when both shoulders push with all their force. A fall with the motors off breaks legs and arms: use a tether.

## The complete robot

- Tested again with their new shape: pelvis, shin and its plate, thigh and its plate, upper arm, forearm, palm, chest, battery case,
  electronics tray, board frame, fuse cover, fan plate and belly cover.
- Not tested again, because their shape is the same: hip yaw link, hip roll link, foot, shoulder link, shoulder cup, head, neck and the
  small parts. Their factors are lowered for the 4 % heavier robot. All parts of the legs and arms were loaded again with the new kneel.
- **Stumble:** 430 N on one foot, three times the robot's weight, with sideways and twisting loads in their worst combination.
- **Kneel:** the hardest moments of 168 simulated emergency stops on stairs, with the gentler kneel of 28 December.
- **Fall:** the hardest moments of 48 simulated falls with one or all motors dead. Most leg parts break there.

## Sun and rain

| | Along the layers | Between them | Where it comes from |
| --- | --- | --- | --- |
| PA12-CF at 60 °C | 0.80 | 0.74 | [Stratasys tests of a similar material](https://prod.stratasys.com/contentassets/70f1601700ab4fd6aaf649cabd6c0490/wp_fdm_temp-vs-material_0824a.pdf) |
| PA12-CF soaked, at 35 °C | 0.88 | 0.77 | [Data sheet of a PA12-CF](https://fiberon.polymaker.com/wp-content/uploads/TDS_FIBERON-PA12-CF10_V1.1_EN.pdf), dry against wet |
| PETG at 60 °C | 0.5 | 0.5 | My estimate. ASA keeps more, so use ASA outdoors |
| PETG soaked | 0.9 | 0.9 | My estimate |
| Carbon plate at 60 °C | 0.95 | 0.95 | My estimate |

The dry strengths are 48, 28 and 20 MPa for PA12-CF (along, across, shear between layers) and 34, 28 and 20 MPa for PETG.

## The battery case

Four M3 x 8 screws go from the case into heat-set inserts in four pads on the chest's back. The deeper case with both packs
(1.46 kg) at 20 times gravity:

| Load | Battery case |
| --- | --- |
| Drop onto the knees | 3.27 |
| Backward | 3.09 |
| Sideways | 1.52 |
| Knock of 500 N on the back | 1.08 |

The pull-out strength of the inserts was not tested. Pull one out of a test print first.

## To go back

`../before_full_build/strider_all_files.zip` holds everything as it was before the full build, and `before/` as it was before the first round.
