# Strider 3: CAD, software and training files

Strider is a two-legged companion robot with two arms, 1.12 m tall and 13.7 kg. This folder holds everything needed to
change it, make it and train it. Nothing has been built yet, and every result comes from calculation and simulation.

| Folder | What it holds |
| --- | --- |
| `cad/freecad/strider.FCStd` | **Start here to change the design.** The whole robot built from FreeCAD features, with sheets for sizes, joint angles and weights |
| `cad/freecad/export_parts.FCMacro` | Writes the parts that you changed as STEP, 3MF and DXF files |
| `cad/strider_whole.step` | The whole robot as solids, every part named and in place |
| `cad/step/` | Each different part by itself, sorted by how it is made |
| `cad/dxf/` | The four flat plates for a cutting shop, in mm |
| `cad/print/` | 14 plates for a printer with a 256 mm bed, sorted by material |
| `cad/parts.csv` | Every part: how many, material, weight, files and print plate |
| `cad/source/` | The design as it was written: one text file per part, with every size and what it is for |
| `software/` | The training package, the MuJoCo model and the calculations. [Guide](software/README.md) |

The GitHub repository holds everything but the files that are too large for it: `strider.FCStd`, `strider_whole.step` and
the folders `cad/step/` and `cad/print/`. They are in the project's files, in `concepts/strider/`.

The same robot in a browser, with sliders for its sizes and joints (private link): https://claude.ai/artifact/Kf6A6QEGd1aicAZcnFDYH8.
Why every part is the way it is (private link): https://claude.ai/artifact/HZ1ws3AG9H4gno7HTaCeTh.

## Before you spend money

1. **Buy one motor of each type first and measure its screw circles.** The makers publish them only as pictures, so the
   circles here are assumed: 34 mm at the front and 49 mm at the back of the J4340 and J4340P, 32 mm on the RobStride 00,
   28 mm on the EduLite 05 and 14 mm on the servo's horn. Every part that holds a motor depends on them.
2. **Have someone qualified check the design** before the robot carries anything or stands near people or on stairs.
   Knees and elbows can crush fingers, and the robot can fall.
3. Print one finger, one motor spacer and one shoulder cup before the large parts, to set your printer's fit.

## Change the design in FreeCAD

Open `cad/freecad/strider.FCStd` in FreeCAD 1.1. The tree on the left holds:

| In the tree | What it is for |
| --- | --- |
| `Dims` | Lengths of thigh, shin, upper arm and forearm, and the place of the hips |
| `Dims_motors` | Diameters and screw circles of the motors and servos. Put the ones that you measured here |
| `Dims_thigh`, `Dims_shin` and so on | The sizes of one part, such as its wall |
| `Pose` | The angle of every joint, with the names and signs of the simulation |
| `Pose_linkages` | Follows by itself. A gap above 0 means that the ankle can't reach that angle |
| `Weights` | What each part and the whole robot weigh now |
| `Parts (change them here)` | The sketches, extrusions, cuts and roundings of every part |
| `Bought parts (simplified solids)` | Motors, servos, bearings, battery and boards. They have no features |
| `Strider` | The robot, with every piece on its joint. Right-hand parts are mirror images and follow by themselves |

**Change a size**

1. Double-click the sheet, such as `Dims`. In column B, type the new value, such as `=215 mm`, and press Enter.
2. Wait. FreeCAD doesn't respond while it rebuilds. On four slow cores, a change in `Dims` or `Dims_motors` took 1 to 2
   minutes, and a change in the sheet of one part up to 40 seconds.
3. Look at `Weights`. A part that suddenly weighs a lot less has lost a piece where two solids join. Undo, and try a
   slightly different value.
4. A feature with a red mark was not built. Undo with Ctrl+Z. If it is a rounding and you want to keep the change,
   double-click it, tick its edges again and press OK.

**Change a shape**

1. In `Parts (change them here)`, open the part and double-click one of its sketches. To add a hole, draw its circle in
   the sketch of a cut that is there already.
2. Close the sketch. If you added or removed lines on an edge that is rounded, tick the edges of that rounding again.

**Write files of the changed parts**

Select the parts and run the macro `cad/freecad/export_parts.FCMacro`. It writes STEP and 3MF files, and DXF files of
flat parts, into a folder `export` beside `strider.FCStd`. With nothing selected it writes every part.

### Sizes that I tried

Each of these rebuilt without an error, one at a time:

| Size | Drawn | Tried |
| --- | --- | --- |
| `thigh_length` | 205 mm | 180 to 270 mm in steps of 5 or 10 mm |
| `shin_length` | 290 mm | 250 to 310 mm in steps of 5 mm |
| `upper_arm_length` | 220 mm | 200 to 230 mm in steps of 5 mm |
| `forearm_length` | 180 mm | 170 to 220 mm in steps of 5 mm |
| `half_hips` | 65 mm | 60, 63, 71, 75 and 80 mm |
| `yaw_behind_hip` | 60 mm | 58 to 75 mm |
| Diameter of each motor | 57, 57 and 52 mm | 1 mm smaller and 0.6 mm larger |
| Each screw circle | see `Dims_motors` | 1, 2, 3 and 4 mm smaller and larger |
| Walls and other sizes of single parts | see the sheets | 40 % of the way to both ends of the range |

A longer thigh or shin also needs new push rods, plates and cables, a new weight in the simulation and new training. The
rods and plates in this file follow by themselves.

These did not build:

| Size | What happens |
| --- | --- |
| `yaw_behind_hip` of 50 to 57 mm | The pelvis's outline or the rounding of its collar fails |
| `ankle_motor_high` and `ankle_motor_low` less than 57 mm apart | The seats of the two ankle motors overlap, and the shin loses its lower half |
| `ankle_height` of 52 mm or less | `foot_back_root` loses its edge. Tick it again |
| `head_radius` of more than 75 mm | The two webs that hold the neck's servo stay where they are, and their roundings fail |
| `battery_case_wall` of more than 1.8 mm | The hollow fails |
| `finger_lean` of 23° or 29° | The cut that slims the finger fails. The angles next to them work |
| `shin_length` of 245 mm or less | The rounding of the calf fails |
| `thigh_length` of 280 mm or more | The rounding of its outer edges fails |

### Where the FreeCAD file differs from the STEP files

I built every part again with FreeCAD's own features and compared it with its STEP file. All screw holes, motor seats
and bearing seats are the same. A few curved walls and inside corners differ:

| Part | Largest difference |
| --- | --- |
| Forearm | 1.3 mm. The edge of the elbow's cover is rounded here, and sharp in the STEP file |
| Shin | 1.2 mm, inside, near the knee |
| Thigh | 0.9 mm |
| Hip roll link | 0.8 mm |
| Chest | 0.7 mm |
| Upper arm | 0.5 mm |
| Battery case, chest window, shoulder link, head shell | 0.2 to 0.4 mm |
| All others | less than 0.05 mm |

### The ankle's real range

The two push rods limit the ankle. With the foot level from side to side it can point down 35° and up 45°. With 22° of
roll, 13° and 23° are left. The simulation and the training already include this.

## Change one part without its history

The STEP files hold exact solids but no sketches or sizes. That is enough to move faces, add or fill holes and cut
pieces off.

**FreeCAD 1.1**

1. `File > Open`, and choose a file from `cad/step/`.
2. Switch to the **Part Design** workbench. Click the part in the tree, then **New Body**. The part becomes the base of
   the body.
3. Click a flat face, then **New Sketch**. Draw the change, and use **Pad** to add material or **Pocket** to cut it.
4. To remove a hole or a rounded edge, switch to the **Part** workbench, select its faces and use `Part > Defeaturing`.
5. Select the body and use `File > Export`.

I tested steps 1 to 3 and the export on the thigh in FreeCAD 1.1.0. Button names can differ slightly in your version.

**Autodesk**

- Fusion: open the Data Panel, choose **Upload**, pick the STEP file, then open it. Change it with direct editing (move
  or delete faces, add holes). It has no feature history.
- AutoCAD: type `IMPORT`, set the file type to STEP and pick the file. The DXF files open with `OPEN`.

I have neither program here, so these steps come from [Autodesk's guide for
Fusion](https://www.autodesk.com/products/fusion-360/blog/import-step-file-into-fusion-360/) and [for
AutoCAD](https://autodesk.com/support/technical/article/Importing-a-STEP-file-into-AutoCAD).

## Make the parts

- **Print** the files in `cad/print/`. Each one sets the walls, infill and supports of its parts, for slicers such as
  OrcaSlicer and PrusaSlicer. Check them against `cad/parts.csv` when you open it, and choose your own profile for the
  material. PA12-CF must be dry, and needs a hardened nozzle and an enclosed printer.
- The soles and the neck are drawn for soft TPU (85A) and the other rubber parts for 95A, but plate 10 holds both. In
  the slicer, delete the ones that don't match the spool, and slice the plate twice.
- **Cut** the files in `cad/dxf/`. Layer CUT is the outline and layer HOLES the holes. Left and right plates are the
  same: turn one over.

  | File | Material | Number |
  | --- | --- | --- |
  | `thigh_plate.dxf`, `shin_plate.dxf` | Carbon fibre plate, 2.5 mm | 2 of each |
  | `crank.dxf` | Aluminium 6061-T6, 4 mm | 4 |
  | `grip_crank.dxf` | Aluminium 5083, 3 mm | 2 |

- **By hand:** the ankle cross (24 mm square aluminium bar, saw and drill), the wrist tube and the push rods.
- **Bought parts** in `cad/step/bought_simplified/` show only the space that they take up. Use the maker's own model for
  details.

## When you change something

The other files don't follow by themselves. These are then out of date:

| You change | Also do this |
| --- | --- |
| The shape of a printed part | Export it with the macro and slice the new 3MF file in place of the one in `cad/print/` |
| A flat plate | Export it with the macro and send the new DXF file to the cutting shop |
| A length, or the weight of a part | Put it in the simulation, see [the software guide](software/README.md#when-you-change-the-robot), and train again |
| A motor | The same, and check its driver limits in the report |

## Corrected since the first package

The package of 25 December, 10:05, had a mistake in the thigh: the wall round the hip motor stopped 0.7 mm short of the
inner cheek, so the two were not joined. Now they are, with a rounded corner all the way along. If you saved the older
files, replace these:

- `cad/step/printed_pa12-cf/thigh_left.step` and `thigh_right.step`
- `cad/print/strider-plate-03-pa12-cf.3mf` and `strider-plate-04-pa12-cf.3mf`
- `cad/strider_whole.step` and `cad/source/thigh.part.txt`

## What is not here

- Most screws, the cables, the small circuit boards and the hand and head cameras are not drawn.
- The screw holes in the motor bodies are not drawn, only those in the parts that hold them.
- There are no assembly instructions, wiring diagram or tolerances yet.
- There is no software for the robot itself yet, and no trained policy.
