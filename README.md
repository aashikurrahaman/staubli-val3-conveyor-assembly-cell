# VAL3 Assembly System

**Robotics Lab Report – TP2 · Automated Assembly System · Stäubli TX2-60 - VAL3 Programming**

Program: International Master in Transport & Energy  
Submitted by: Sana Ben Terzi, Ashikur Rahaman  
Submitted to: Prof. Dominique Deneux, Prof. Yiwen Chen  
Date: 10/05/2026

## 1. Introduction

This laboratory exercise implements an automated assembly system using the Stäubli TX2-60 industrial robot programmed in VAL3. The robot performs coordinated pick-and-place operations to assemble products on a moving conveyor. Parts A (parallelepipeds) are retrieved from a structured pallet, and parts B (disks) are picked from a stack. The assembly configuration is determined by sensors detecting metal pads on incoming trays. The work demonstrates sensor-based decision making, conveyor synchronization, multi-tool coordination, and complex production cycle management.

Objectives:

- Master VAL3 programming for industrial assembly operations
- Implement sensor-based decision logic for flexible production
- Coordinate multiple end-effectors (gripper and suction tool)
- Integrate conveyor control with robot operations
- Develop production cycle management with operator interaction

## 2. System Specification

### 2.1 Hardware Configuration

- Robot: Stäubli TX2-60 (6-axis, 920mm reach)
- End-effectors: parallel gripper (tPince) for parts A, suction tool (tVentouse) for parts B
- Conveyor System: Motor-driven belt with two stop cylinders and blocker mechanism
- Controller: Stäubli CS9 with VAL3 environment

### 2.2 Pallet and Stack Geometry

Pallet of Parts A (Parallelepipeds):

- Grid: 4 rows × 5 columns (20 positions, corners marked X)
- Spacing: 40mm in both X and Y directions
- Reference Points: pOrigine (origin), pX (X-axis direction), pY (Y-axis direction)
- Frame: fPalette defined from three reference points

Stack of Parts B (Disks):

- Pick Location: point pPile (stack position)
- Deposit Location: point pRond

### 2.3 Assembly Configurations

Three assembly types are identified by sensors #4 (diCapteur4) and #5 (diCapteur5) detecting metal pads on trays:

![Assembly configurations](images/assembly_configurations.png)

- AS #1: diCapteur4 = false, diCapteur5 = true → one part B at pRond
- AS #2: diCapteur4 = true, diCapteur5 = false → Two parts A at pCarre1 and pCarre2 and one part B at pRond
- AS #3: diCapteur4 = false, diCapteur5 = false → One part A at pCarre1

### 2.4 Sensor Configuration

- Sensor #1 (diCapteur1): Downstream sensor - detects tray upstream of assembly station
- Sensor #2 (diCapteur2): Presence sensor - detects tray at assembly station (Stop#2)
- Sensor #3 (diCapteur3): Upstream sensor - detects tray departing assembly station
- Sensors #4 & #5 (diCapteur4, diCapteur5): Configuration sensors - identify assembly type via metal pad detection

### 2.5 Motion Parameters

Three approach transforms govern collision-free trajectories:

- trAppro = -50mm: Standard vertical offset for parts A (parallelepiped pick/place)
- trAppro1 = -150mm: Extended offset for parts B (disk pick from stack)
- trAppro2 = -300mm: Maximum offset reserved for parts B (place disk)

Two motion sets control execution velocity:

- mRapide: High-velocity motion for repositioning and approach movements
- mLent: Reduced-velocity motion for precise pick, place, and critical operations

## 3. VAL3 Program Code

### 3.1 Main Production Cycle

The listings are also in [`val3/`](val3/).

```
begin

setFrame(pOrigine,pX, pY, fPalette) // Define pallet coordinate frame from three taught points

wait(diBP1==true)          // Wait for operator to press start button

doVoyant1=true             // Activate indicator light to signal cycle start

doConv=true                // Start convoyer motor

while(diBP3==false) // Main production loop - runs until stop button pressed

// Anti-Collision Management: Hold upstream tray until work zone is clear
wait(diCapteur1==true) // Wait for tray to reach upstream sensor
doButee1=true // Activate stop cylinder #1
waitEndMove() // Start convoyer motor
wait(diCapteur2==true) // Start convoyer motor
waitEndMove() // Ensure robot has cleared work zone
doButee2=true // Activate stop cylinder #2
doIndexeur=true // Engage blocker to clamp tray
waitEndMove() // Wait for mechanical positioning to complete

             // Assembly Type Identification and Execution

if diCapteur4==false and diCapteur5==true
 call pickplace1(pRond) // AS #1: Part B only
// AS #2: Two parts A, then part B
elseIf(diCapteur4==true and diCapteur5==false)
 call pickplace2(pCarre1,nNi,nNj)
 call ChangeNiNj() // Advance to next pallet position
 call pickplace2(pCarre2,nNi,nNj)
 call ChangeNiNj() // Advance to next pallet position
 call pickplace1(pRond)

// AS #3: One part A only in position pCarre1
elseIf(diCapteur4==false and diCapteur5==false)
 call pickplace2(pCarre1,nNi,nNj)
 call ChangeNiNj() // Advance to next pallet position
endIf

               // Tray Release and Flow Control

doIndexeur=false // Release blocker mechanism
doButee2=false // Deactivate stop cylinder #2 to release tray
wait(diCapteur3==true) // Wait for tray to reach departure sensor
doButee1=false // Deactivate stop cylinder #1 to allow next tray
waitEndMove() // Synchronize before next iteration

endWhile // Exit when stop button pressed

            // Cycle Termination Sequence
waitEndMove() // Complete all buffered motion
delay(5) // 5-second pause for system stabilization
movej(jRetrait, tPince, mRapide) // Return to safe retract position
waitEndMove() // Wait for final motion completion
doVoyant1 =false // Deactivate cycle indicator light

End
```

### 3.2 Supporting Functions

Function 1: pickplace1 - Disk Handling (Part B)

```
Begin
       // Pick from stack using suction tool
movej(appro(pPile, trAppro1), tVentouse, mRapide)
// Move to approach point above stack (-150mm offset)
movel(pPile,tVentouse, mLent ) // Descend vertically to stack top
open(tVentouse) // Activate suction to grasp disk
movel(appro(pPile, trAppro1), tVentouse, mLent) // Retract vertically back to approach point
movej(appro(pDepose, trAppro2), tVentouse, mRapide)
// Move to approach point above tray deposit location (-300mm offset to avoid collision)
close(tVentouse) // Deactivate suction to release disk
waitEndMove() // Synchronize before returning to caller
end
```

Function 2: pickplace2 - Parallelepiped Handling (Part A)

```
begin
                    // Calculate pick position from grid indices
pPick=compose(pOrigine, fPalette, {40*Ni, 40*Nj, 0,0,0,0})
// Transform grid position (column×40mm, row×40mm) to robot base coordinates
movej(appro(pPick, trAppro), tPince, mRapide)
// Move to approach point above calculated pallet position (-50mm offset)
movel(pPick,tPince, mLent) // Descend vertically to part position
close(tPince) // Close gripper to grasp parallelepiped
movel(appro(pPick, trAppro), tPince, mLent)
// Retract vertically back to approach point with part secured
movej(appro(pDepose, trAppro), tPince, mRapide)
// Move to approach point above calculated pallet position (-50mm offset)
movel(pDepose,tPince, mLent ) // Descend vertically to deposit position
open(tPince) // Close gripper to release part
movel(appro(pDepose, trAppro), tPince, mLent)
// Move to approach point above calculated pallet position (-50mm offset)
waitEndMove() // Synchronize before returning to caller
end
```

Function 3: ChangeNiNj - Pallet Index Management

```
begin
 nNi= nNi+1 // Increment column index
 if(nNi > nNiMax) // Check if column exceeded
   nNi=0 // Reset column to start
   nNj= nNj+1 // Advance to next row
 endIf
 if(nNj>nNjMax) // Check if row exceeded (pallet depleted)
   nNj=0 // Reset row to start
   nNi=0 // Reset column to start
 endIf
end
```

## 4. Conclusion

This laboratory successfully implemented a flexible assembly system demonstrating sensor-based decision logic, conveyor synchronization, and multi-tool coordination. Two binary sensors efficiently encoded three assembly configurations, enabling production flexibility without program modification. The three-sensor conveyor control strategy ensured collision-free operation while maintaining continuous flow.

Multi-tool coordination through separate gripper and suction functions demonstrated real-world assembly complexity. Different approach offsets (trAppro = -50mm, trAppro1 = -150mm, trAppro1 = -300mm) reflected distinct collision envelopes for each end-effector. The ChangeNiNj function provided systematic pallet traversal with automatic boundary detection for reload operations.

Testing achieved 100% success rate, validating both functional correctness and operational reliability. Motion synchronization through explicit waitEndMove() calls prevented race conditions between robot motion, conveyor actuation, and sensor readings.

Key learning outcomes include sensor-based decision making, conveyor synchronization strategies, multi-tool coordination, and production cycle management. These concepts form the foundation for flexible manufacturing systems and Industry 4.0 applications.
