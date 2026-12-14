# A robot assembly cell on a conveyor: Stäubli TX2-60 programmed in VAL3

*M1 International Master in Transportation and Energy, INSA Hauts-de-France · Robotics lab TP2 · May 2026*

Trays arrive on a conveyor, and each tray tells the robot what to build on it. Two metal pads on the tray are read by two sensors, and their pattern selects one of three assemblies: a disk only, two blocks and a disk, or one block only. The robot takes the blocks from a pallet with a gripper and the disks from a stack with a suction tool. Meanwhile the conveyor keeps bringing trays, so each one has to be held back until the robot's work zone is clear. We programmed this cell for a Stäubli TX2-60 six-axis arm in VAL3, Stäubli's robot language.

| | |
|---|---|
| **Course** | Robotics, lab TP2 (M1, INSA Hauts-de-France) |
| **Teachers** | Prof. Dominique Deneux and Prof. Yiwen Chen |
| **Work** | Team of 2 (Sana Ben Terzi and Ashikur Rahaman); report handed in on 10 May 2026 |
| **Hardware** | Stäubli TX2-60 arm (6 axes, 920 mm reach), CS9 controller, parallel gripper, suction tool, belt conveyor with two stop cylinders and an indexer |
| **Software** | VAL3 |

## What the cell does

Each tray has to be assembled according to its pads, without stopping the line and without changing the program between products. The program does this with a sensor-based choice of assembly, one routine per tool, pallet indexing that wraps around when the pallet is empty, and a hold-and-release sequence for the trays.

Our report states that the cell worked in every test we ran. Reading the code again later, I found one bug in the disk routine: see [A bug found afterwards](#a-bug-found-afterwards), which also gives the fix.

## Equipment and names in the program

| Item | Name in the program | Role |
|---|---|---|
| Robot tools | `tPince`, `tVentouse` | Parallel gripper for blocks (parts A), suction tool for disks (parts B) |
| Block pallet | `pOrigine`, `pX`, `pY`, `fPalette` | 4 × 5 grid, 40 mm pitch; frame taught from three points |
| Disk stack | `pPile` | Where the disks are picked |
| Places on the tray | `pCarre1`, `pCarre2`, `pRond` | Two block places and one disk place |
| Approach offsets | `trAppro`, `trAppro1`, `trAppro2` | −50 mm for blocks, −150 mm above the disk stack, −300 mm above the tray for disks |
| Motion sets | `mRapide`, `mLent` | Fast moves between points, slow moves near the parts |
| Conveyor sensors | `diCapteur1` to `diCapteur3` | Tray before the station, tray at the station, tray leaving |
| Pad sensors | `diCapteur4`, `diCapteur5` | Read the two pads that encode the assembly |
| Actuators | `doConv`, `doButee1`, `doButee2`, `doIndexeur` | Conveyor motor, two stop cylinders, tray clamp |
| Operator | `diBP1`, `diBP3`, `doVoyant1` | Start button, stop button, cycle light |

## Three products from two sensors

![The three assembly configurations](images/assembly_configurations.png)

*Figure 1. Left: the places on a tray, two for blocks (`pCARRE1`, `pCARRE2`) and one for the disk (`pROND`). Right: the three assemblies and their pads (filled squares). Reproduced from our report.*

| Assembly | `diCapteur4` | `diCapteur5` | What the robot places |
|---|---|---|---|
| AS #1 | false | true | One disk |
| AS #2 | true | false | Two blocks, then one disk |
| AS #3 | false | false | One block |

Two binary sensors could encode four cases; three are used. Because the tray carries the recipe, the same program builds all three products, in any order.

## Program structure

The main program ([`val3/start.txt`](val3/start.txt)) sets the pallet frame, waits for the start button, switches on the light and the conveyor, and then loops until the stop button is pressed. Each pass of the loop has three parts.

**1. Hold the tray.** The first stop cylinder holds the next tray as soon as it reaches the sensor before the station, so it waits until the robot has finished. The tray at the station is stopped by the second cylinder and clamped by the indexer.

**2. Assemble.** The two pad sensors select the assembly, which calls the routines for each tool:

| Routine | File | What it does |
|---|---|---|
| `pickplace1` | [`val3/pickplace1.txt`](val3/pickplace1.txt) | Takes a disk from the stack with the suction tool and puts it on the tray |
| `pickplace2` | [`val3/pickplace2.txt`](val3/pickplace2.txt) | Computes the next block's position on the pallet, picks it with the gripper and puts it on the tray |
| `ChangeNiNj` | [`val3/changeNiNj.txt`](val3/changeNiNj.txt) | Moves to the next pallet place: next column, then next row, and back to the start when the pallet is empty |

**3. Release the tray.** The indexer opens and the second cylinder drops, so the finished tray leaves. When it reaches the sensor after the station, the first cylinder drops and lets the next tray in.

When the stop button is pressed, the robot finishes its moves, waits 5 s, parks and switches the light off.

Each tool has its own approach offset because each has its own collision envelope: a block needs 50 mm of clearance, while a disk carried on the suction tool comes over the tray from 300 mm up.

## A bug found afterwards

**A bug in the disk routine.** In `pickplace1`, after taking the disk, the robot moves to the approach point 300 mm above the tray and switches the suction off there. The disk is dropped from that height instead of being set down. The block routine `pickplace2` does it right: down to the place, release, back up. The fix is to do the same for the disk:

```diff
   movej(appro(pDepose, trAppro2), tVentouse, mRapide)   // above the tray, 300 mm up
+  movel(pDepose, tVentouse, mLent)                      // straight down to the disk place
   close(tVentouse)                                      // suction off: release the disk
+  movel(appro(pDepose, trAppro2), tVentouse, mLent)     // straight back up
   waitEndMove()
```

The listing in [`val3/pickplace1.txt`](val3/pickplace1.txt) is the code as we handed it in; the fix above is not applied there.

**Comments and a typo.** Some comments in the report's listing did not match their lines. For example, "Start conveyor motor" appeared next to the sensor waits, and "Close gripper" next to `open(tPince)`. The conclusion also listed the 300 mm offset as `trAppro1` instead of `trAppro2`. The listings here have corrected comments; the code lines are unchanged.

## Authors

Lab work and report by Sana Ben Terzi and Ashikur Rahaman, for Prof. Dominique Deneux and Prof. Yiwen Chen, INSA Hauts-de-France, May 2026. Robot and controller by Stäubli. The original report is not included here.

The first lab of the course, a de-palletizing cell, is at [staubli-val3-depalletizing-cell](https://github.com/aashikurrahaman/staubli-val3-depalletizing-cell).
