# Strider stress test, 27 December 2026

Report: https://claude.ai/artifact/QyTi5A1afagaiF3qNtEqmv

| File | What it is |
| --- | --- |
| `new_parts/*.step` | Six parts that the test made stronger. The same parts are now in `../cad/step/` under their old names |
| `results.csv` | Lowest safety factor of every part in every load case, and where it is (mm, in the part's own frame) |
| `before_after.png`, `large_parts.png` | Pictures of where the parts are loaded |
| `before/` | The README, the folder `cad/` and the zip file as they were before the new parts went in |

## The new parts

They are in the FreeCAD file, the text sources, the STEP files, the print plates and `parts.csv` since 27 December 2026.

- Neck post: print it standing on its front (layers normal to X). It uses the same screws, whose heads now sit in counterbores.
- Head shell: print it as before (layers normal to Z), with 4 walls. Use it together with the new neck post.
- Neck: the soft gaiter is 27 mm tall instead of 30 mm, because the deck of the new neck post is lower.
- Wrist tube: drill one 5 mm hole at 46 mm above the wrist instead of cutting the slot.
- Grip links: wider, still 4 mm thick.

## The battery case

Nothing held the battery case to the robot. Four M3 x 8 screws now go from the case into heat-set inserts in four new pads on
the chest's back. Lowest safety factors with the case and both packs (1.5 kg) at 20 times gravity:

| Load | Battery case | Chest around the pads |
| --- | --- | --- |
| Drop onto the knees | 3.44 | 4.27 |
| Backward | 3.38 | 3.87 |
| Forward | 3.84 | 4.54 |
| Sideways | 1.96 | 7.88 |
| Knock of 500 N on the back | 1.28 | not tested |

The knock bends the case's rear wall, which is as it was. The pull-out strength of the inserts was not tested.

## To go back

Copy `before/README.md`, `before/cad/` and `before/strider_all_files.zip` over the ones in the folder above.
