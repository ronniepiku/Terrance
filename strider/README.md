# Strider 3: CAD, software and training files

Strider is a two-legged companion robot with two arms, 1.12 m tall and 14.38 kg. This folder holds everything needed to
change it, make it and train it. The design is complete on the computer: every board, cable, plug, screw, bearing and seal has
its place. Nothing has been built yet, and every result comes from calculation and simulation.

**Use this set and not the first one of 25 December, 10:05.** The motors and servos had wrong sizes and screw holes there.
See [Corrected since the first package](#corrected-since-the-first-package).

| Folder | What it holds |
| --- | --- |
| `cad/freecad/strider.FCStd` | **Start here to change the design.** The whole robot built from FreeCAD features, with sheets for sizes, joint angles and weights |
| `cad/freecad/export_parts.FCMacro` | Writes the parts that you changed as STEP, 3MF and DXF files |
| `cad/strider_whole.step` | The whole robot as solids, every part named and in place |
| `cad/step/` | Each different part by itself, sorted by how it is made |
| `cad/dxf/` | The four flat plates for a cutting shop, in mm |
| `cad/print/` | 15 plates for a printer with a 256 mm bed, sorted by material |
| `cad/parts.csv` | Every part: how many, material, weight, files and print plate |
| `cad/screws.csv` | All 322 screws: thread, length, head, number and place |
| `cad/source/` | The design as it was written: one text file per part, with every size and what it is for |
| `fea/` | The stress test: results, limits and the files as they were before it. [Guide](fea/README.md) |
| `electrical/` | The circuit: parts with prices, all 47 cables with their lengths, and the calculations. [Guide](electrical/README.md) |
| `software/` | The training package, the MuJoCo model and the calculations. [Guide](software/README.md) |

The GitHub repository holds everything but the files that are too large for it: `strider.FCStd`, `strider_whole.step` and
the folders `cad/step/` and `cad/print/`, and the pictures, STEP files and backup in `fea/`. They are in the project's files, in `concepts/strider/`.

The same robot in a browser, with sliders for its sizes and joints (private link): https://claude.ai/artifact/Kf6A6QEGd1aicAZcnFDYH8.
It still shows the parts from before the stress test and none of the electronics.
Why every part is the way it is (private link): https://claude.ai/artifact/HZ1ws3AG9H4gno7HTaCeTh.

## Before you spend money

1. **Buy one motor of each type, one servo and one motor cable first, and measure them.** The motors' sizes and screw
   holes now come from the makers' own CAD files and drawings: [J4340](https://github.com/dmBots/DM-J4340-2EC),
   [J4340P](https://github.com/dmBots/DM-J4340P-2EC), [RobStride 00 and EduLite
   05](https://github.com/RobStride/product_information). Those of the STS3215 servo come from the public model of the
   [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100), a robot arm that uses the same servo. Three sizes are still
   open:
   - The height of the servo's two plugs. I assumed that they stand 9.5 mm above the case. That leaves 3.7 mm in the palm
     and 2 mm in the forearm, where their wires have to bend too.
   - The outside of the motor cable's plug, an XT30(2+2). I assumed 7.6 × 15 mm, and the openings for it are 8.3 to 9 mm
     by 17 to 18 mm.
   - The length of the RobStride 00. Its maker gives it only to 1 mm.
2. **Wet-test one motor before you buy the other nineteen.** See [Rain and the outdoors](#rain-and-the-outdoors).
3. **Have someone qualified check the design and the circuit** before the robot carries anything or stands near people or on stairs.
   Knees and elbows can crush fingers, and the robot can fall.
4. Print one finger and one shoulder cup before the large parts, to set your printer's fit. An EduLite 05 has to slide
   into the cup.

## Colours and lights

Strider is black, with red accents and red slanted eyes (chosen on 27 December).

| Colour | Parts | How |
| --- | --- | --- |
| Black | All other printed parts | Black PA12-CF, PETG and TPU |
| Red | Eyes (`eye_left`, `eye_right`) | Translucent red filament, glued inside the visor |
| Red | Shoulder cups | Red PA-CF, or paint |
| Red | Finger pads | Red TPU 95A |
| Red | Ankle cranks | Red anodising, or paint |
| Red on yellow | Emergency stop button | As before. Don't paint it black |

- **The print plates are sorted by material, not by colour.** When you open one, delete the red parts and print them
  from the red spool, or the other way round.
- **Lights:** a red LED goes behind each eye. The V on the chest is two 2 mm red LED filaments that lie on the surface,
  each with its ends through two small holes. Close those holes with clear silicone. Their driver and cables are in the CAD
  and in the cost, the LEDs and filaments themselves are not drawn.
- Black shells get hotter in the sun than white ones. For outdoor use, print the shells in black ASA, see
  [Rain and the outdoors](#rain-and-the-outdoors). PETG can soften from about 70 °C, so keep it out of hot cars and long direct sun.

## Change the design in FreeCAD

Open `cad/freecad/strider.FCStd` in FreeCAD 1.1. The tree on the left holds:

| In the tree | What it is for |
| --- | --- |
| `Dims` | Lengths of thigh, shin, upper arm and forearm, and the place of the hips |
| `Dims_motors` | Diameters and screw circles of the motors and servos. If yours measure differently, change them here |
| `Dims_thigh`, `Dims_shin` and so on | The sizes of one part, such as its wall |
| `Pose` | The angle of every joint, with the names and signs of the simulation |
| `Pose_linkages` | Follows by itself. A gap above 0 means that the ankle can't reach that angle |
| `Weights` | What each part and the whole robot weigh now |
| `Parts (change them here)` | The sketches, extrusions, cuts and roundings of every part. The two eyes are plain solids |
| `Bought parts (simplified solids)` | Motors, servos, bearings, battery, computer and camera. They have no features |
| `Strider` | The robot, with every piece on its joint. Right-hand parts are mirror images and follow by themselves. The boards, cables, screws, plugs and seals hang here too, as plain solids |

**Boards, cables, screws and seals don't follow a change of size.** They are plain solids on the joint where they belong. A
cable loop is drawn for the standing pose and doesn't bend when you turn a joint. To hide them, search the tree for the name.

**Change a size**

1. Double-click the sheet, such as `Dims`. In column B, type the new value, such as `=215 mm`, and press Enter.
2. Wait. FreeCAD doesn't respond while it rebuilds. On four slow cores, a change in `Dims` or `Dims_motors` took 1 to 2
   minutes, and a change in the sheet of one part up to 40 seconds.
3. Look at `Weights`. A part that suddenly weighs a lot less has lost a piece where two solids join. Undo, and try a
   slightly different value.
4. A feature with a red mark was not built. Undo with Ctrl+Z. If it is a rounding and you want to keep the change,
   double-click it, tick its edges again and press OK.

The radius of a rounding is not in the sheets, because FreeCAD's rounding tool takes no formula. Double-click the rounding
in the tree and type the radius there.

**Change a shape**

1. In `Parts (change them here)`, open the part and double-click one of its sketches. To add a hole, draw its circle in
   the sketch of a cut that is there already.
2. Close the sketch. If you added or removed lines on an edge that is rounded, tick the edges of that rounding again.

**Write files of the changed parts**

Select the parts and run the macro `cad/freecad/export_parts.FCMacro`. It writes STEP and 3MF files, and DXF files of
flat parts, into a folder `export` beside `strider.FCStd`. With nothing selected it writes every part.

### Sizes that I tried

I tried these on the file of 25 December. Since then the pelvis, chest, thigh, shin, shin plate, upper arm, forearm, palm,
battery case and tray have got new holes and walls, and I haven't repeated all of them.

In the final file of 28 December I changed `thigh_length` to 215 and `shin_length` to 280 mm together. All parts rebuilt in 75 seconds.

Each of these rebuilt without an error, one at a time:

| Size | Drawn | Tried |
| --- | --- | --- |
| `thigh_length` | 205 mm | 180, 195, 215, 247 and 270 mm |
| `shin_length` | 290 mm | 250, 270, 280, 298 and 310 mm |
| `upper_arm_length` | 220 mm | 200, 210, 212, 224 and 230 mm |
| `forearm_length` | 180 mm | 170, 176, 190, 196 and 220 mm |
| `half_hips` | 65 mm | 60, 62, 71 and 80 mm |
| `yaw_behind_hip` | 60 mm | 58 to 75 mm |
| `ankle_motor_high`, `ankle_motor_low` | 75 and 133 mm | 73 to 80 mm, 128 to 137.8 mm |
| Diameter of each motor | 57, 57 and 46 mm | 1 mm smaller and 0.6 mm larger |
| Each screw circle | see `Dims_motors` | 1 mm smaller and larger, some 2 mm |
| `thigh_wall`, `shin_wall` | 2.7 mm | 2 to 4 mm, 2 to 3.5 mm |
| `thigh_waist`, `thigh_slim` | 43 and 25 mm | 42.5 to 50 mm, 23.5 to 30 mm |
| Walls and other sizes of single parts | see the sheets | 40 % of the way to both ends of the range |

I also changed several at once in the whole robot, and every part was built again in 75 to 95 seconds:

- `thigh_length` 215, `shin_length` 280, `upper_arm_length` 210 and `forearm_length` 190 mm.
- `half_hips` and `yaw_behind_hip` 70 mm.
- All motor diameters and all screw circles.

A longer thigh or shin also needs new push rods, plates and cables, a new weight in the simulation and new training. The
rods and plates in this file follow by themselves. The stress test holds only for the sizes as drawn.

These did not build:

| Size | What happens |
| --- | --- |
| `yaw_behind_hip` of 57 mm or less | The rounding of the pelvis's collar fails |
| `thigh_length` of 280 mm or more | The rounding of its outer edges fails |
| `shin_length` of 245 mm or less | The rounding of the calf fails |
| `thigh_waist` of 42 mm or less | The thigh and its knee bearing can't be joined |
| `thigh_slim` of 23 mm or less | A rounding fails |
| `thigh_cheek` of 7.52 mm, `forearm_cover` of 7.18 mm | A rounding loses its edge. The sizes next to them work |
| `ankle_height` of 52 mm or less | `foot_back_root` loses its edge. Tick it again |
| `head_radius` of more than 75 mm | The two webs that hold the neck's servo stay where they are, and their roundings fail |
| `battery_case_wall` of more than 1.8 mm | The hollow fails |
| `finger_lean` of 23° or 29° | The cut that slims the finger fails. The angles next to them work |

### Where the FreeCAD file differs from the STEP files

I built every part again with FreeCAD's own features and compared it with its STEP file. All screw holes, motor seats
and bearing seats are the same. A few curved walls and inside corners differ:

| Part | Largest difference |
| --- | --- |
| Shoulder link | 1.5 mm, where a rounding ends |
| Shin | 1.2 mm, on the inner side below the knee, where the cheek runs into the calf |
| Thigh | 1.2 mm, in an inside corner above the knee |
| Forearm | 0.9 mm |
| Hip roll link | 0.8 mm |
| Chest | 0.7 mm |
| Upper arm | 0.6 mm |
| Battery case, chest window | 0.4 mm |
| Head shell | 0.2 mm |
| All others | less than 0.1 mm |

With these parts in place of the STEP files, nothing touches while the joints move either.

`strider_whole.step` was written from the FreeCAD file, so it has the same shapes, names and colours. It is 45 MB with every screw
and cable, and takes a few minutes to open.

### The ankle's real range

The two push rods limit the ankle. With the foot level from side to side it can point down 35° and up 45°. With 22° of
roll, 13° and 23° are left. The simulation and the training already include this.

### Where the limbs can hit each other

I checked 14 poses with everything fitted: knees and hips fully bent, arms raised, wrists and head turned, packs half out.
No part, board, plug or seal touches another part of its own limb. Two things need the software, because each joint is
inside its own limits:

- Both hips turned 40° inwards, or both legs swung 20° inwards: the thighs hit each other.
- A leg lifted 110° with its hip turned 40°: the thigh hits an arm that hangs down.

When the head nods, its shell presses on the soft neck. That is intended.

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
- **Look at each printed leg part before you use it.** The [stress test](fea/README.md) is for a good print. If the layers
  bond at only 40 % of the material's strength, the legs break in a stumble.
- **Print the neck post standing on its front**, as it lies in plate 5. Upright, the layers part at the roots of its cheeks.
- The soles and the neck are drawn for soft TPU (85A) and the other rubber parts for 95A, but plate 10 holds both. In
  the slicer, delete the ones that don't match the spool, and slice that plate twice. Plate 11 is all 95A.
- **Cut** the files in `cad/dxf/`. Layer CUT is the outline and layer HOLES the holes. Left and right plates are the
  same: turn one over. After cutting, countersink the six 4.3 mm holes of each crank for M4 screws.

  | File | Material | Number |
  | --- | --- | --- |
  | `thigh_plate.dxf`, `shin_plate.dxf` | Carbon fibre plate, 2.5 mm | 2 of each |
  | `crank.dxf` | Aluminium 6061-T6, 5 mm | 4 |
  | `grip_crank.dxf` | Aluminium 5083, 3 mm | 2 |

- **By hand:** the ankle cross (24 mm square aluminium bar, saw and drill), the wrist tube and the push rods.
- **Bought parts** in `cad/step/bought_simplified/` show only the space that they take up. Use the maker's own model for
  details.

## Which screws hold the motors

The lengths are for the parts as drawn, checked against the depth of the threads in the makers' files. Don't use longer
screws in the back of a J4340, J4340P or RobStride 00: those threads are only 4 mm deep. The numbers are for one side of
the robot, and each row that says "before" is a step that you can't do later.

| Motor | Side of the motor | Screws | Good to know |
| --- | --- | --- | --- |
| Hip yaw (RobStride 00) | Back, on the pelvis | 4 × M3 × 8 | From above |
| | Output, on the hip yaw link | 5 × M3 × 14 | Through the five key holes, **before** the hip roll motor goes in |
| Hip roll (J4340P) | Back, on the hip yaw link | 4 × M3 × 10 with 0.5 mm washers | |
| | Output, on the hip roll link | 6 × M3 × 12 and three 4 × 12 mm steel pins | Put the pins into the motor first. The screws go in from inside the link, **before** the hip pitch motor |
| Hip pitch (J4340) | Back, on the hip roll link | 4 × M3 × 10, countersunk | **Before** the thigh goes on |
| | Output, on the thigh plate | 6 × M3 × 8 and three 4 × 8 mm steel pins | Glue the pins in. They share the torque with the screws |
| Knee (J4340) | Back, in the thigh | 4 × M3 × 10, countersunk | **Before** the shin goes on |
| | Output, on the shin plate | 6 × M3 × 8 and three 4 × 8 mm steel pins | Glue the pins in |
| Upper ankle (EduLite 05) | Back, in the shin | 4 × M3 × 8, low heads | Through the slots in the inner side |
| Lower ankle (EduLite 05) | Back, in the shin | 4 × M3 × 10, heads at most 2 mm high | **Before** the shin plate goes on. 0.5 mm is left between the heads and the plate |
| Both ankles | Output, on the cranks | 6 × M4 × 8, countersunk, on each crank | One small M4 washer (8 mm wide, 0.5 mm thick) on each screw **between** motor and crank |
| Shoulder pitch (J4340P) | Back, in the chest | 4 × M3 × 8 | From inside the empty chest, with a short key |
| | Output, on the shoulder link | 6 × M3 × 12 | From inside the link, **before** the shoulder roll motor goes in |
| Shoulder roll (RobStride 00) | Back, in the shoulder link | 4 × M3 × 8 | |
| | Output, on the shoulder cup | 6 × M3 × 18 | From the front of the shoulder, at any time |
| Shoulder yaw (EduLite 05) | Back, in the shoulder cup | 2 × M3 × 12 at the rear, 2 × M3 × 16 in front | From above, **before** the cup goes onto the shoulder roll motor |
| | Output, on the upper arm | 4 × M4 × 12 | From below, **before** the elbow motor goes in. The motor's own three pins carry the torque |
| Elbow (J4340P) | Back, in the upper arm | 4 × M3 × 8 | |
| | Output, on the forearm | 6 × M3 × 10 | |

The shin has eight holes behind each ankle motor and only four are used, because the same motor sits differently in the
left and the right leg. Put the motor's socket in its opening, and use the four holes that line up.

## Rain and the outdoors

I designed for steady moderate rain and splashes, air from 0 to 35 °C, and a black shell at up to about 60 °C in the sun. I chose
these limits myself. They are not a tested or certified protection class. Strider must not stand in water deeper than its soles.

| Place | What keeps the water out |
| --- | --- |
| Every joint | A felt ring full of waterproof grease between the motor's turning face and the link |
| Motor seams and the edges of the carbon plates | Neutral-cure silicone. The kind that smells of vinegar corrodes copper |
| Every motor plug | A rubber boot filled with dielectric grease |
| Every hole for a cable | A rubber grommet that fits the cable tightly |
| Chest and pelvis seam, fuse cover, chest window | Silicone or a 1 mm rubber gasket |
| Boards | Clear coating spray on both sides. Mask the plugs first |
| Air way | The air comes in behind the battery case. It leaves through slots that look down, with 10 mm of open foam above them |
| Depth camera | A clear acrylic window in place of the printed PETG one, which the camera can't see through |
| Speaker, microphones, stop button | A sealed cone, waterproof membranes, and a button rated IP65 |

- **Print plates 12 to 15 in black ASA in place of PETG** for a robot that lives outdoors. The files and wall counts stay the
  same. ASA softens near 100 °C and PETG near 80 °C, and it stands sunlight better. It weighs about 100 g less and is at least as
  strong, so the stress test for PETG is on the safe side. It warps more: use an enclosed printer and a brim.
- **The motors have no rain rating.** Seal one, let it turn, spray it with water for 10 minutes, wait an hour and open it.
  Only buy the others when it is dry inside.
- The battery is up to 50 V. Dry the robot before you open it, and never touch its inside while it is wet.
- Charge it indoors and only above 0 °C.
- Wet PA12-CF is softer: about 12 % weaker along the layers and 23 % between them. The [stress test](fea/README.md) gives the
  factors for wet and for hot parts.

## Which screws hold the servos

The horn and the idler of a servo have M3 threads. They are 2.5 mm thick with 1.5 mm of air behind the horn, so don't use
longer screws there. The case has plain holes for self-tapping M2 screws, near the four corners of its front and its back.

| Servo | Side of the servo | Screws | Good to know |
| --- | --- | --- | --- |
| Turning the head | Case, under the chest's top | 4 × M2 × 6 | From above, **before** the neck post stands on it |
| | Horn, on the neck post | 4 × M3 × 6 | Put the soft neck on the post first. The screws go in from above, through the post, **before** the nodding servo |
| Nodding the head | Horn and idler, on the neck post's cheeks | 4 × M3 × 6 on each side | **Before** the head goes on |
| | Case, in the head | 2 × M2 × 6 on each side | Lower the head onto the servo. The screws go in through the opening for the visor, with a short screwdriver |
| Wrist | Horn, on the wrist coupler | 4 × M3 × 6 | From below, **before** the tube goes into the coupler |
| | Case, in the forearm | None | The seat in the forearm and the hatch hold it |
| Grip | Horn, on the grip crank | 4 × M3 × 5 | **Before** the servo goes into the palm |
| | Case, in the palm | 4 × M2 × 10, each with a 3 mm spacer | The spacers go between the palm and the servo's back. The screws go in from the wrist side, **before** the hand goes onto the forearm |

Plug in the servo's cable before you close its seat. It leaves the palm through the wrist tube. The tube has one 5 mm hole
for it, so thread the wires first and crimp the plugs after that.

The heads of the screws in the neck post's cheeks sit 2 mm deep in the plastic, so the same M3 × 6 screws still fit.

## Which screws hold the rest

`cad/screws.csv` lists all of them. Use stainless steel screws outdoors, with grease where they meet the carbon plates.

| What | Screws | Good to know |
| --- | --- | --- |
| Carbon plate on the thigh and on the shin | 9 and 7 × M3 × 10 | Seal the plate's edge with silicone |
| Foot on the ankle cross | Shoulder pin 8 × 44 and two 5 mm shoulder screws | |
| Push rods | M4 × 20 at the upper crank, M4 × 16 at the lower one, two M4 × 25 with nuts at the foot | The upper bolt swings in the curved opening of the shin plate |
| Hand on the wrist tube | M3 × 35 with a locknut | |
| Wrist tube in the coupler | M3 × 25 with a locknut | |
| Chest on the pelvis | 12 × M3 × 10 | From outside, into the pelvis's collar |
| Fan plate, and the fan below it | 4 × M3 × 8 and 4 × M3 × 25 | **Before** the chest goes on. The four short ones cut their thread in the pelvis |
| Board frame | 2 × M3 × 25 | Through the chest's sides, into heat-set inserts in the frame |
| Electronics tray with the computer | 2 × M3 × 10 | Through the chest's back, **before** the battery case |
| Fuse cover | 2 × M3 × 8, countersunk | On its gasket |
| Belly cover | 2 × M3 × 10 | The last part. Put the foam above its slots first |

Twelve M3 heat-set inserts, 5.7 mm long, go in before assembly: four for the battery case and two for the fuse cover in the
chest, and two each in the electronics tray, the board frame and the belly cover.

## Order of assembly

1. Melt in the inserts, coat the boards, and press in the bearings.
2. **Legs**, from the hip down: motors with their seals and boots, then the cable, then the carbon plate. In the shin, lay the
   flat cable of the lower ankle motor in its slot before that motor goes in.
3. **Arms**, from the shoulder down, in the order of the two tables above. Thread the wrist's wires before you crimp the plugs.
4. **Pelvis:** hip yaw motors, both leg cables through the grommets, then the fan plate with its fan.
5. **Chest:** shoulder motors, arm cables, then the tray with the computer, then the board frame with its boards.
6. Plug in everything, put the chest on the pelvis, and test each limb by itself without its fuses in the others.
7. Neck, head, fuse cover, battery case, packs and belly cover.

I worked this order out from the drawings and tested it only as far as the reach of a key and the way of a cable. Expect to
change it.

## Which screws hold the battery case

Four M3 × 8 screws hold the case to four pads on the chest's back, 50 mm to the left and right of the middle.

1. Melt an M3 heat-set insert, at most 5.7 mm long, into the 4 mm hole of each pad. Do this before the chest is assembled.
2. Take the battery packs out and hold the case against the pads.
3. Put each screw through the 7 mm hole in the back of the case, with a long 2.5 mm hex key. The heads must be at most
   6 mm wide. They end up below the inner face, clear of the packs.

The screws hold the case and both packs, about 1.6 kg, at 20 times gravity with a safety factor of 1.96 or more. The inserts'
own pull-out strength is not part of that number: pull one out of a test print first.

## When you change something

The other files don't follow by themselves. These are then out of date:

| You change | Also do this |
| --- | --- |
| The shape of a printed part | Export it with the macro and slice the new 3MF file in place of the one in `cad/print/` |
| A flat plate | Export it with the macro and send the new DXF file to the cutting shop |
| A length, or the weight of a part | Put it in the simulation, see [the software guide](software/README.md#when-you-change-the-robot), and train again |
| A motor | The same, and check its driver limits in the report |

## Changed after the stress test, 27 December 2026

`fea/before/` holds the files as they were before.

| Part | What is new |
| --- | --- |
| Neck post | Cheeks 5.2 mm thick and wider at their roots, a thicker deck, and another way to print it |
| Head shell | The webs beside the nodding servo are 3.2 mm thick and reach further into the shell. Print it with 4 walls |
| Neck | 27 mm tall in place of 30 mm |
| Wrist tube | One 5 mm hole in place of the slot |
| Grip links | Wider, still 4 mm thick |
| Battery case | Four seats for screws and two strips on its front wall. Print it with 5 walls and with support |
| Chest | Four pads on its back, with holes for heat-set inserts |

They added 54 g. The weights of the whole robot are in the next section.

## The full build, 27 December 2026, evening

| Part | What is new |
| --- | --- |
| Pelvis | Walls of 4.2 mm in place of 3.2 mm, a thicker band round each hip bearing, 2 mm pads under the yaw motors' screws (now M3 × 8), a slot for the leg cables, and holes for the fan plate and the belly cover |
| Shin | A slot for the lower ankle motor's cable, which had no way out, and an entry hole for the leg cable |
| Shin plate | A curved opening. The old plate blocked the bolt between the upper crank and its rod, so the leg could not be assembled |
| Battery case, cap and pack | 12 mm deeper, for the packs' protection boards |
| Chest | Lugs for the board frame, a window for the fuses, and holes for the arm cables |
| Electronics tray | Held by two screws, with room for the boards |
| Thigh, upper arm, forearm, palm | Holes with grommets for the cables |
| Board frame, fuse cover, fan plate, belly cover | New parts, on plate 15 |

- They and all fitted things make Strider 0.5 kg heavier than in the simulation before. The CAD and the simulation now both have 14.38 kg.
- `before_full_build/strider_all_files.zip` is the whole package as it was. Unpack it to go back.
- On plates 10 and 12 three parts moved, because the battery cap and the tray grew.
- The emergency kneel in `software/scripts/stops.py` is slower and higher. In 144 new simulated stops it loads the hips about
  40 % less than the old one. The head touches a step a little more often, in 9 of 100 stops and at up to 0.8 m/s.

## Corrected since the first package

In the package of 25 December, 10:05, I had assumed the motors' screw circles and the servos' case. The CAD files of the
motors' makers and the public servo model show others:

| | First package | Now |
| --- | --- | --- |
| J4340 and J4340P, output | 6 screws on 34 mm | 6 × M3 on 27 mm and three 4 mm pins on 24 mm |
| J4340 and J4340P, back | screws on 49 mm | 4 × M3 on 38 mm, 4 mm deep |
| RobStride 00, output and back | 32 mm, back not drawn | 6 × M3 on 27 mm, 4 × M3 on 38 mm |
| EduLite 05, output and back | 28 mm, back not drawn | 6 × M4 on 24 mm, 4 × M3 on 38.5 mm |
| EduLite 05, diameter | 52 mm | 46 mm |
| STS3215 servo, screw holes in the case | 4 in front, 20 mm apart, at both ends | 4 in front and 4 at the back, 20.5 mm apart, 8.3 and 29 or 32.8 mm from the horn's middle |
| STS3215 servo, shape | A plain block, 35 mm thick | 36.4 mm from horn to idler, with a raised gear cover, a box and two plugs |

These 20 parts changed because of it, so replace every file of them: pelvis, hip yaw link, hip roll link, thigh, thigh
plate, shin, shin plate, crank, chest, shoulder link, shoulder cup, upper arm, forearm, forearm hatch, wrist coupler, wrist
tube, palm, neck post, neck and head shell.

- The motor spacers are gone.
- The hip roll link is now different for the left and the right side, and the cranks are 5 mm thick.
- Every motor has an opening for its plug, and a key reaches every screw in the list above.
- The shoulder pitch motors now sit against the arms. There was a gap of 15 mm.
- In the thigh, the wall round the hip motor joins the inner cheek. It stopped 0.7 mm short of it.
- The simulation and the training package have the new weights. Strider weighs 13.84 kg there, and it was
  13.70 kg. Start from this version of `software/`, not from the first one.
- In the stair simulation Strider now climbs with higher hips and with its weight nearer to its ankles. With the old
  posture a shin could catch the next step on steep stairs, and the ankle motors ran hotter. With more than 2 kg in its
  hands it leans less, which spares the hips.

All other printed parts, the push rods, the ankle cross and `grip_crank` are as they were. The numbers of the print plates
are new.

## What is not here

- No part has been printed, and no board has been powered. The calculations can't replace those tests.
- There are no tolerances on the drawings. Print a test piece for each fit.
- The LEDs, zip ties, wire ends and crimps are not drawn. The boards are plain blocks of the maker's size. Some sizes
  are assumed, see `electrical/parts.csv`.
- There is no software for the robot itself yet, and no trained policy.
