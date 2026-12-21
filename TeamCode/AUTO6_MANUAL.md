# Auto6 Limelight: operation manual

> **Auto10 Other Side** (2026-12-12) is Auto7 No Camera that, after the GARDEN, does not go back to the wall it shot from: it turns around in the lane corner by your alliance wall, drives up that lane and into the **other** wall, shoots the CELL there, and parks in the LOADING ZONE. Normal start (your GARDEN's wall: red AUDIENCE C1, blue OPPOSITE D6): *shoot here > GARDEN > across to the other wall > shoot there > park*, about 25 s. From the other wall (red C6, blue D1, with SQUARE set to that wall's CELL): *shoot here > across + GARDEN > shoot at the GARDEN's wall > park*. Without a camera it takes **every volley as tipping the HIVE** (Auto7: never tipped), which is why the next volley goes at the other CELL; if a volley does not tip it, the next one goes into a CELL that is down. Same INIT buttons as Auto7 (SQUARE "NORMAL" = the CELL at your GARDEN's wall is up). The **Pinpoint** positions the robot the whole run, turns on the spot included (Auto6 / Auto7 use the wheels in turns); CROSS still switches to the wheel encoders. Before the push into the far wall it stops in the lane in front of the shooting spot (the simulator's robot slid over the midline there otherwise). **Auto10.java is one file that builds on its own** (Auto6's code is inside it as `Auto10Base`), so it can be uploaded to the OnBot Java editor without Auto6.java.

> **Auto7 No Camera** (2026-12-10) is the same OpMode without the Limelight: pick **Auto7 No Camera** on the Driver Station instead of Auto6 Limelight. Same buttons in INIT, same routes, same settings (they live in Auto6.java), same run log. It never looks at the HIVE, never refuses a shot for a missing tag, and does no tip check: after every volley it takes the HIVE as **not tipped**, so it shoots, collects the GARDEN and shoots the **same CELL** again if the time allows. If a volley really tips the HIVE, the next volley goes at a CELL that is down. **Changed 2026-12-10 (evening):** CROSS starts on **PINPOINT** in Auto7 (press it for the wheel encoders). Which CELL is up comes from the SQUARE pick only (nothing picked = the CELL at your own GARDEN's wall); if that CELL is at the other wall, Auto7 drives there to shoot. It parks in the LOADING ZONE if the time allows.

> **Auto8 Red Garden Park** (2026-12-12) is a fixed plan for **red only, AUDIENCE WALL (tile C1, the GARDEN's wall) only**, with no camera at all: place the robot as for Auto6 (intake flat on the audience wall, launcher pointed at the AUDIENCE CELL), INIT, START. It shoots 4 from where it was put (siphon forward, back, forward), waits **10 s** on the wall (pressing into it for the last second), then drives straight **under the HIVE** launcher first (X 60) to past the HIVE, then **left** (toward the red alliance wall) into the **LOADING ZONE** (tile A5) to park. About 20 s in all. In INIT, **SQUARE** switches the route to **ROUND THE HIVE** (Auto6's park route, nothing under the HIVE); **CROSS** switches PINPOINT (default) / WHEEL ENCODERS. If something blocks it under the HIVE, it backs out and goes round. CIRCLE / TRIANGLE / dpad do nothing in Auto8.

## Quick start (1 minute)

For a driver who has never run it. The same steps are on the one-page card below: share the image
[`AUTO6_QUICK_CARD.png`](AUTO6_QUICK_CARD.png) with the drive team.

![Auto6 driver card](AUTO6_QUICK_CARD.png)

1. **Place the robot** on one of the 4 start tiles (map on the card): **intake flat against the wall**, camera and launcher **facing our HIVE**, launcher **pointed straight back at the CELL**, **4 POLLEN** loaded. **The first 4 shots go from exactly where you put it: it does not move or aim first.**
2. **INIT**: Driver Hub ▸ AUTONOMOUS ▸ **Auto6 Limelight** ▸ **INIT**. Hands off the robot for 1 second.
3. **Pick** on either gamepad:
   * **CIRCLE** = RED, **TRIANGLE** = BLUE
   * **dpad up or down** = start spot: **AUDIENCE WALL** (red C1, blue D1) ↔ **OPPOSITE WALL**, the wall opposite the audience (red C6, blue D6). Either button flips it; it starts on AUDIENCE WALL.
   * **SQUARE** = which CELL is up: CAMERA (the camera decides) → AUDIENCE (the CELL on the audience-wall side) → OPPOSITE
   * **CROSS (X)** = what says where the robot is: **WHEEL ENCODERS** (default) ↔ PINPOINT
4. **Check** the Driver Hub screen:
   * The top line, e.g. `>> RED | AUDIENCE WALL C1 | AUDIENCE CELL UP <<`, and the map under it match the field.
   * **Camera** starts with **OK**. A WARNING: check the alliance and the tile.
   * The **SHOOT** line says `it will shoot from here`. `!! NO tag ...`: the camera does not see the CELL behind the robot, and **it will not shoot at a CELL it cannot see**.
   * **Up** says **CAN'T TELL** or the wrong CELL: press **SQUARE** until it shows the CELL that is really up.
   * **Odometry** says **WHEEL ENCODERS** (the default), or **PINPOINT pods + hub IMU heading READY** if you picked the Pinpoint with CROSS (X).
5. **START**, hands off. **STOP** stops it at any time. TeleOp is selected for you afterwards.

Everything below is detail: setup, what the robot does, and what each message means.

---

## What Auto6 is

OpMode on the Driver Hub: **Auto6 Limelight** (AUTONOMOUS list). Code: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auto6.java`.

Auto6 is Auto5 (the run-tested camera auto) with six changes:

1. It uses the **Limelight 3A** to see the HIVE, instead of the webcam.
2. The **turret does not move**. `turretspinner` is held still with the brake on. If the robot has to aim, it turns its whole body.
3. The **goBILDA Pinpoint** can track where the robot is. Since 2026-12-09 this is a pick in INIT, the **CROSS (X)** button: **WHEEL ENCODERS** (the four drive-wheel encoders + the Control Hub IMU, as in Auto5) or **PINPOINT**. It starts on the wheel encoders. With the Pinpoint picked, the wheel encoders still take over if the Pinpoint is missing or acts up.
4. **It lines up by the IMU, not by the camera** (changed 2026-12-08, after it kept realigning a robot that was already lined up). The camera only says **which CELL is up** and whether the HIVE tipped. It never turns, slides or moves the robot.
   * The **first volley** is shot from exactly where the drive team put the robot: no push into the wall, no turn, no slide, no looking around.
   * **Every later volley** is shot pressed flat on a wall, straight behind the CELL. The robot turns only if the IMU heading says the launcher points more than 5 degrees off the CELL.
5. **It keeps as far from everything as it can** (changed 2026-12-08: avoid the FLOWERS and the centre, never drive in the lanes along the walls). Every wall has a FLOWER, so every wall counts as 7 in. thicker than it is. The routes run down the **middle of the second lanes**: 27 in. from our alliance wall, 30 in. from the near wall and from the far wall, with 11 to 14 in. free on each side of the robot. It never slides along a wall. It goes to a wall only straight on, at a shooting spot or the GARDEN corner, and it turns around in the lane corner by our alliance wall, the roomiest place on our side.
   * Odometry keeps it on the route: every move is planned from where the robot really is, and every wall it presses puts its position **and its heading** right again.
6. **No tag, no shot** (changed 2026-12-08): it shoots only when the camera, in the look just before the volley, sees at least one tag of the CELL it is shooting at. With the Limelight unplugged or covered, Auto6 does not shoot at all.

In AUTO only TIPS score, 20 points each. So the robot shoots only at the CELL that points up, looks again to see if the HIVE tipped, collects the GARDEN, shoots the CELL that is up then, and parks in the LOADING ZONE if there is time, otherwise backs off the wall (LEAVE).

---

## 1. One-time setup

Do these once, and again whenever the robot changes.

### 1a. Robot Configuration (Driver Hub, Configure Robot)

Auto6 looks up these names. They must match exactly, in lowercase.

| Name | Device | Needed? |
|---|---|---|
| `topleft` `topright` `bottomleft` `bottomright` | drive motors | yes |
| `mainmotorintake` | intake motor | yes |
| `leftfeeder` `rightfeeder` | feeder CR servos | yes |
| `servosiphon` | siphon CR servo | yes |
| `flywheel` (or the older name `turret`) | flywheel motor | yes |
| `imu` | Control Hub IMU | recommended (backup heading) |
| `limelight` | Limelight 3A (Scan finds it as an Ethernet Device) | **needed to shoot**: without it the robot shoots nothing and only parks |
| `pinpoint` | I2C device, type **goBILDA Pinpoint Odometry Computer**, on the I2C port its cable plugs into | only needed for the PINPOINT pick (CROSS). Without it the robot uses the wheel encoders, as Auto5 |
| `turretspinner` | turret motor | optional (if it is there, Auto6 brakes it and keeps it still) |

Ports are listed in `TeamCode/HARDWARE_CONFIG.md`. The `biobuzz` config in the repo does **not** have `pinpoint` yet, so add it on the Driver Hub.

### 1b. Pinpoint pod settings

1. Run **Pinpoint Test**.
2. Push the robot **forward** by hand: the X count must go up. Push it **to its left**: the Y count must go up. If one goes the wrong way, flip that direction in Pinpoint Test.
3. Measure the pod offsets and check the pod kind (4-bar or swingarm), as described in Pinpoint Test.
4. Copy the five values from `PinpointTest.java` to the same names in `Auto6.java`, so the two files match:

| Constant in Auto6.java | Now | Set it to |
|---|---|---|
| `X_POD_OFFSET_MM` | 79 (estimate, 2026-12-09) | how far the forward pod is to the robot's left of its middle, mm. From a run log's half turn and a photo, not yet measured: tape, or the spin test below |
| `Y_POD_OFFSET_MM` | -176 (estimate, 2026-12-09) | how far the sideways pod is in front of the middle, mm (behind = minus). Same source |
| `POD_KIND` | `goBILDA_4_BAR_POD` | 4-bar or swingarm, the pods on the robot |
| `X_POD_DIRECTION` | `FORWARD` | measured 2026-12-09 by pushing the robot, after the pod cables were swapped (see below): one tile back, the X count fell by 12,201 |
| `Y_POD_DIRECTION` | `REVERSED` | measured the same way: one tile to its left, the Y port's raw count fell by 11,966 |

5. Build and install the app again.

Auto6 checks the pods against the wheels while it drives. If a pod counts backward, hardly counts, or counts a very different distance, it turns the Pinpoint off for the rest of the run and says which constant to fix (see section 6).

### 1c. Limelight pipeline

* Slot **1** must be the AprilTag pipeline with tag size **82.55 mm**.
* At INIT Auto6 reads slot 1. It changes the slot only if it is not AprilTags or has the wrong tag size. It **never** changes exposure or gain, so tune those on the Limelight's web page and they stay.
* The **Camera setup** line in INIT says what it found.

---

## 2. Before every match

* [ ] Battery charged.
* [ ] **Turret centered**: point the launcher straight back, the way the camera looks. Auto6 never turns it.
* [ ] **4 POLLEN loaded.** Auto6 starts with 4 and cannot sense them.
* [ ] Limelight cable in, light on. Without the camera it does not shoot.
* [ ] Place the robot on its start spot: **front (intake) pressed FLAT against the wall**, back (camera and launcher) facing our HIVE, square to the wall, **launcher pointing at the CELL**.
* [ ] **This placement IS the aim.** The first volley goes from exactly there, and the heading at START is what the IMU counts from for the rest of AUTO. 2 degrees crooked is about 2 in. off at the CELL and about 4 in. sideways by the far wall.

| Start spot | Red tile | Blue tile | Front pressed on |
|---|---|---|---|
| AUDIENCE WALL (the default) | C1 | D1 | the audience wall |
| OPPOSITE WALL (press dpad up or down once) | C6 | D6 | the wall opposite the audience |

Spots and CELLs are named by their wall, the same words for red and blue (changed 2026-12-09; before, they were called NEAR and FAR, counted from each alliance's own GARDEN, so blue's "near" was on the other side of the field from red's). The field is a half-turn copy for blue: **red's GARDEN is by the audience wall, blue's GARDEN is by the opposite wall.** The start on your GARDEN's wall (red C1, blue D6) is the one with the full plan, see section 4.

The route notes and the settings table further down still say near and far, as the code does: **near = your GARDEN's wall** (red: audience wall, blue: opposite wall), **far = the other wall**.

There is no side-wall start.

---

## 3. INIT: pick, check, wait

Select **Auto6 Limelight** and press **INIT**. **Don't touch the robot for about a second** after INIT, because the Pinpoint calibrates its IMU then.

### Buttons (either gamepad, REV gamepad symbols)

| Button | Does |
|---|---|
| **CIRCLE** | RED alliance |
| **TRIANGLE** | BLUE alliance |
| **dpad up** or **dpad down** | start spot: AUDIENCE WALL ↔ OPPOSITE WALL (either button flips it, so one working button is enough) |
| **SQUARE** | which CELL is up: CAMERA → AUDIENCE → OPPOSITE → CAMERA ... |
| **CROSS (X)** | what says where the robot is: WHEEL ENCODERS ↔ PINPOINT |

If nothing is pressed, Auto6 uses RED, AUDIENCE WALL, CAMERA, WHEEL ENCODERS. The wall picks stay as they are when you change the alliance: BLUE with nothing else pressed is the AUDIENCE WALL too, tile D1 (before 2026-12-09 it was D6). (On an Xbox-style gamepad the same buttons are B, Y, X and A.)

### Wheel encoders or Pinpoint (CROSS)

* **WHEEL ENCODERS** (default): the position comes from the four drive-wheel encoders, the heading from the Control Hub IMU. This is Auto5's odometry. Mecanum wheels slip, most of all sideways, so the position drifts more: in the simulator about 3 in. over a match with normal noise.
* **PINPOINT**: the position comes from the Pinpoint's two pods, the heading from the Control Hub IMU (since 2026-12-09, `PINPOINT_HEADING_FROM_HUB`; the Pinpoint's own gyro is the spare). More exact (about 1 in. in the simulator), but only if the pods are set up right (1b). Why not the Pinpoint's own heading: on this robot it counted a half turn 2 % too long, jumped 10.8° at a hard stop and read 266.2° flat in the GARDEN corner where the hub IMU read 269.8° (run logs 14 and 15).
* Each press of CROSS flips it. The `CROSS (X) position by:` line and the **Odometry** line show the pick.
* Whichever is picked, the other one is still read: the **Pinpoint** line during AUTO shows `pods / wheels`, and the run log has both, so one run tells you whether they agree.

### Which CELL is up (SQUARE)

* **CAMERA** (default): the Limelight decides from what it sees in INIT.
* If the **Up** line says **CAN'T TELL**, or you can see the HIVE and the camera's answer is wrong: press **SQUARE** until it shows the CELL that is really up.
* This matters most when **the CELL on the other wall is up**, not the one behind the robot. From its spot the camera often sees no tags of the CELL behind it. Without your pick it looks, does not shoot (no tag, no shot), and then crosses; with the right CELL picked it crosses at once, about a second sooner.

### The INIT screen

Example: red alliance, on the audience wall, audience-wall CELL up.

```
######## AUTO6 LIMELIGHT + WHEEL ENCODERS ########
>> RED  |  AUDIENCE WALL C1  |  AUDIENCE CELL UP <<
 +WALL OPPOSITE AUDIENCE--+
R|          O             |B
R|          .             |B
R|    .......             |B
R|L   .                   |B
R|    .                   |B
R|    .   ddddhhhh        |B
R|    .   UUUUhhhh        |B
R|    .                   |B
R|    .                   |B
R|   ........             |B
R| ....    ..             |B
R| G       .v             |B
 +--------AUDIENCE--------+
R red wall  B blue wall  RED = us   A O start spots
^ robot (points where the intake faces)  U/d our CELL up/down
h their HIVE  G GARDEN  L park  . route  @ preview
@ preview of the plan:  7.0 s of 29.0   now: GARDEN
   CIRCLE red / TRIANGLE blue
   DPAD up or down start: [AUDIENCE WALL]  opposite wall
   CROSS (X) position by: [WHEEL ENCODERS]  pinpoint
   SQUARE up CELL: [CAMERA] audience  opposite   (the camera sees it)
CHECK: robot on tile C1, front FLAT on the AUDIENCE wall, back to the RED HIVE
       launcher pointing at the CELL: the first shots go from exactly here, no aiming
PLAN: shoot AUDIENCE > [GARDEN] > cross > shoot OPPOSITE > LEAVE (about 29.0 s)
SHOOT: it sees 3 of the AUDIENCE CELL's 4 tags: it will shoot from here
Camera : OK: RED AUDIENCE straight behind, 53 in.: matches RED, AUDIENCE WALL
Limelight : connected, 46 pictures a second
Camera setup : slot 1 is AprilTags, tag size 82.55 mm: OK (nothing written)
Up : AUDIENCE 3 tags 30.6 in. up | OPPOSITE 4 tags 9.8 in. up -> AUDIENCE CELL UP
Odometry : WHEEL ENCODERS + hub IMU (the CROSS pick). Pinpoint READY, not used
Pods : X 0  Y 0 (push it forward: X goes up; to its left: Y goes up)
Turret : OFF: held still (brake). Point the launcher straight back.
Heading : -90.0 deg (start 270)   hub tilt +0 +0 (flat floor: 0 0)
```

Check from top to bottom:

1. **`>>` line**: alliance, start spot and tile, and the CELL it thinks is up. These must match the field.
2. **Map**: the whole field as the audience sees it (audience at the bottom, red wall on the left). `v ^ < >` is the robot, `U` / `d` our CELL up / down, `h` their HIVE, `G` GARDEN, `L` the LOADING ZONE, `.` the route it will drive: down the middle of the lanes, away from the walls and the HIVE. Check it against the real field. **`@` is a preview:** it drives the planned route on the map again and again, 3 times as fast as the real thing, and the line under the map says how far into the plan it is and which step that is. The robot itself does not move.
3. **CHECK**: where the robot must stand and point. Compare with the robot: it shoots the first volley from exactly there.
4. **PLAN**: the steps and the time they should take. The step the `@` preview is in stands in `[brackets]`.
5. **SHOOT**: `it sees N of the ... CELL's 4 tags: it will shoot from here`. `!! NO tag ... in view` means it will not shoot from this spot: normal when that CELL is down (it goes to the other one); if that CELL is up, turn the robot's back to it. `!! NO LIMELIGHT` / `no pictures` means it will not shoot at all.
6. **Camera**: should start with **OK**. A **WARNING** means check the alliance and the spot (section 6).
7. **Odometry**: **WHEEL ENCODERS + hub IMU** by default. After CROSS (X) it should say **PINPOINT pods + hub IMU heading READY**. The title at the very top says the same: `AUTO6 LIMELIGHT + WHEEL ENCODERS` or `+ PINPOINT`.
8. **Turret**: should say **OFF: held still**.
9. **Heading** and **hub tilt**: on a flat floor the tilt is `+0 +0`.

Changing the alliance or the spot resets the robot's position to that spot, so you can pick in any order.

---

## 4. What the robot does after START

The plan depends on the start spot and which CELL is up. Times are estimates.

| Red start | Blue start | CELL up | Plan |
|---|---|---|---|
| AUDIENCE WALL (C1) | OPPOSITE WALL (D6) | the one behind the robot | shoot it > GARDEN > cross > shoot the other CELL > LEAVE (29.0 s) |
| AUDIENCE WALL (C1) | OPPOSITE WALL (D6) | the other one | cross > shoot > park (16.3 s) |
| OPPOSITE WALL (C6) | AUDIENCE WALL (D1) | the one behind the robot | shoot it > cross + GARDEN > shoot the other CELL > LEAVE (25.9 s) |
| OPPOSITE WALL (C6) | AUDIENCE WALL (D1) | the other one | cross > shoot > GARDEN > park (28.1 s) |

The first two rows are the start on your GARDEN's wall. The PLAN line on the INIT screen spells the plan out with the wall names, for example `shoot AUDIENCE > GARDEN > cross > shoot OPPOSITE > LEAVE`.

The drives take longer than before 2026-12-08 because they go down the middle of the lanes, not along the walls: GARDEN and back about 10 s, a crossing about 8.5 s (simulator times; the real ones are in the run log).

During the run:

* **First volley: no movement at all before it.** The robot shoots from where it was placed.
* **The routes:** off the wall straight into the lane, down the middle of the lanes (27 in. from our alliance wall, 30 in. from the near / far wall), straight lines only. Never along a wall, never under the HIVE. A crossing turns around in the lane corner by our alliance wall.
* **Before it first drives off** from the start spot it pushes into the start wall for half a second, to sit flat on it: that is the heading it steers by all the way. (Never before the first volley.)
* **Later volleys:** from the lane it drives straight into the wall behind the CELL and shoots from there, flat on the wall. Near wall: 57 in. from our alliance wall, straight behind the CELL. Far wall: 61 in., because that wall's FLOWER is on the alliance-wall side of the spot (`FAR_SHOT_X`). It turns before a shot only if the IMU heading says the launcher is more than 5 degrees off (`AIM_CLOSE`).
* **No tag, no shot:** if the look before a volley shows no tag of the CELL behind the robot (after a second look), it does not shoot there. It crosses to the other CELL once and tries there. No tag there either, or no pictures from the camera: it shoots nothing more and parks.
* The camera never moves the robot: no aim turn from the tags, no slide along the wall, no turning to search for tags, no correction of the position or the heading.
* Before each volley the camera checks that the CELL behind is up. **If it is down, the robot does not shoot.** It crosses to the other CELL instead (and back again at most once).
* After a volley it looks again to see if the HIVE tipped. If it did, the other CELL is up and the robot goes there next. If it did not, it shoots the same CELL again after the GARDEN.
* The camera changes the plan only when two looks agree. If the tip check gets no answer, the robot assumes the volley tipped the HIVE.
* **Clock rule**: before each step it checks that the step still fits in the 30 s. If not, it skips to the end and parks or does LEAVE. A last volley is still shot with about 4 s left; its tip check is then skipped.
* It never drives past the midline (G402): its edge stays about 1.5 in. short of it.
* When AUTO ends, the Driver Hub selects **TeleOp** by itself.

Press **STOP** on the Driver Hub at any time to stop everything.

---

## 5. The screen during AUTO

Top to bottom:

* **`>>` line**: alliance, start spot, the SQUARE pick, seconds left.
* **Map**: the same field, with `o` where the robot has driven.
* **Step / Doing / Thinks**: the current step, what it is doing, and which CELL it thinks is up and why. Camera reads follow, then a timeline of finished steps.
* **Odometry**: X, Y, heading and the source (**PINPOINT** or **WHEELS**).
* **Pinpoint**: status, and pods-to-wheels ratios (forward / sideways, about 1.0 when everything is right), plus skipped readings.
* **Wheel FL/FR/BL/BR**: ticks and power. `NOT COUNTING` = encoder cable. `BACKWARD (fixed)` = that encoder counts the other way, and Auto6 handles it.
* **Flywheel**: RPM now and the target (2800).
* **Log**: the run log file for this run.

---

## 6. Messages and what to do

| Line | Message | What to do |
|---|---|---|
| Camera | `NO PICTURES from the Limelight yet` | Check its cable and power. Wait a few seconds after INIT. Without pictures it does not shoot. |
| SHOOT | `!! NO tag of the AUDIENCE / OPPOSITE CELL in view: it will NOT shoot from here` | Normal if that CELL is down: it goes to the other CELL. If that CELL is up: turn the robot so its back (camera) faces the CELL, and check that nothing covers the Limelight. |
| SHOOT | `!! NO LIMELIGHT` / `!! no pictures from the camera yet` | Cable, power, `limelight` in the configuration. Until it has pictures it will not shoot at all. |
| AUTO | `NO tag of the ... CELL in view ...: NO SHOT` | The camera did not see the CELL it was about to shoot at. Check the camera's mount and tilt, and where the robot stood. |
| AUTO | `stopped N in. short of the wall` | Something was between the robot and the wall (a FLOWER, a robot). It kept its position as it was. |
| AUTO | `flat on the wall: heading put right by N deg` | Normal: pressed on a wall, the heading is corrected. Often more than 3 deg = the robot was placed crooked at the start. |
| Camera | `the Limelight is NOT on slot 1` | Set the Limelight to pipeline 1 (AprilTags) on its web page. |
| Camera | `no HIVE tags in view` | Normal on some spots when the CELL behind is down. Check that the robot faces our HIVE, and set SQUARE by hand. |
| Camera | `WARNING: it sees mostly the BLUE/RED HIVE. Is RED/BLUE right?` | Check the alliance (CIRCLE / TRIANGLE). It can also show when the CELL behind is down; if the alliance is right, set SQUARE by hand. |
| Camera | `WARNING: ... is straight behind. Is the start spot right?` | Check the spot (dpad) and that the robot stands on the right tile. |
| Camera | `no CELL straight behind` | The robot is off its tile or not square. Re-place it. |
| Camera setup | `FIXED to AprilTags, 82.55 mm` | Fine. Auto6 fixed slot 1 for you. |
| Camera setup | `did NOT stick` | Fix slot 1 on the Limelight's page (AprilTags, tag size 82.55 mm). |
| Limelight | `tags WITHOUT 3D: turn 3D on in its pipeline` | It can still tell which CELL is up, less exactly. Turn 3D on in the pipeline. |
| Up | `CAN'T TELL` | Press SQUARE to pick the CELL that is up. |
| Odometry | `WHEEL ENCODERS + hub IMU (the CROSS pick)` | Normal: the default. Press CROSS (X) for the Pinpoint. |
| Odometry | `WHEELS + IMU (no "pinpoint" in the configuration...)` | Only matters if you want the Pinpoint: add `pinpoint` to the Robot Configuration (1a). |
| Odometry | `PINPOINT CALIBRATING` / `NOT_READY` | Wait a second without touching the robot. |
| Odometry | `PINPOINT FAULT_..._POD_NOT_DETECTED` | Check the pod cable to the Pinpoint. |
| Pods | X or Y going the wrong way when pushed | Flip that pod's direction (1b). |
| AUTO | `PINPOINT OFF: the X/Y pod counts BACKWARD: flip X/Y_POD_DIRECTION` | Flip that direction in Auto6.java and PinpointTest.java. |
| AUTO | `PINPOINT OFF: the X/Y pod hardly counts` | Check that the pod touches the floor and its cable is in. |
| AUTO | `PINPOINT OFF: the pods count 0.67 x the wheels' distance: is POD_KIND right` | Set POD_KIND to the pods on the robot. |
| AUTO | `odometry: the Pinpoint is not answering ...: on the wheels now` | It lost the Pinpoint for a moment. It goes back to the Pinpoint when it answers again. Check the I2C cable if it happens often. |
| IMU | `Hub isn't mounted the way HUB_LOGO / HUB_USB say` | Fix HUB_LOGO / HUB_USB in Auto6.java to match how the Control Hub is mounted. |
| Turret | `no "turretspinner" in the configuration` | Fine. Nothing to hold. Make sure the launcher points straight back. |

---

## 7. After the match: the run log

Every run writes `/sdcard/FIRST/data/auto6-log-N.csv` on the Control Hub. N counts up with each run, and the **Log** line shows the name. It records, every loop, where the robot thinks it is (Pinpoint and wheels), where it is driving to, the motor commands, every camera look and every note.

To fetch it, plug the Control Hub into the laptop and run:

```
adb pull /sdcard/FIRST/data/auto6-log-N.csv
```

The `odometry` column says PINPOINT or WHEELS for each row. Look for `PINPOINT OFF` notes.

---

## 8. Settings you may change (Auto6.java)

| Constant | Now | What it does |
|---|---|---|
| `RPM` | 2800 | flywheel speed for every volley |
| `CAMERA_DECIDES` | true | false = the camera only reports on the screen and never changes the plan |
| `TRUST_START` | true | true = the first volley is shot exactly as placed (no wall push, turn, slide or search). false = Auto5's way: push into the start wall first, then aim |
| `CAMERA_AIMS` | false | false = aim by the IMU + odometry. true = Auto5's way: the camera's tags turn the robot |
| `AIM_CLOSE` | 5 deg | launcher within this of the CELL = lined up, no turn |
| `SHOOT_NEEDS_TAG` | true | true = no shot unless the camera sees a tag of the CELL it shoots at. false = as before: without tags it shoots by the plan |
| `CAMERA_TURNS` | true | false = never turn before a shot at all, whatever the IMU says |
| `GARDEN_RETURN_X` | 57 (= `SHOT_X`) | where it goes into the near wall after the GARDEN. 57 = straight behind the CELL, no turn. 52 = shorter trip, then an 8 degree turn |
| `FAR_SHOT_X` | 61 | where it goes into the FAR wall, inches from our alliance wall. Between that wall's FLOWER and the midline there are only about 20 in. for the 17 in. robot. **Measure:** from our alliance wall to the FLOWER's edge on the midline side, add 9.5. Never more than 62 |
| `WALL_KEEP` | 7 in. (guess) | how far a FLOWER reaches into the field: every wall counts as this much thicker. Bigger = the lanes move further from the walls |
| `FLOWERS` | far wall, 44.5 to 51.5 in. from our alliance wall (not measured) | FLOWERS it knows the place of |
| `HIVE_BOX` | 47.27 to 96.73 across, 52.53 to 91.47 along (not measured) | the HIVE frame it drives round. The lanes are halfway between it and the walls |
| `WALL_FIXES_HEADING` | true | pressed flat on a wall, the heading is put right (up to 6 deg). false = the IMU's heading is never corrected |
| `SCAN_WHEN_NO_TAGS` | false | true = Auto5's way: no tags in view, it backs off the wall and turns up to 30 degrees each way to find them |
| `CAMERA_FIXES_HEADING`, `CAMERA_FIXES_X` | false, false | true = Auto5's way: a camera look may change where the robot thinks it points / stands |
| `PIPE_TAGS` | 1 | Limelight slot with the AprilTag pipeline |
| `FIX_PIPELINE` | true | false = never write to the Limelight, only report what is wrong |
| `CAMERA_BACK`, `CAMERA_HEIGHT`, `CAMERA_PITCH` | 8 in., 8 in., 15 deg (guesses, not measured) | where the Limelight sits: behind the robot's middle, above the floor, tilted up |
| `PINPOINT_DEFAULT` | false | what it starts with before CROSS is pressed: false = wheel encoders, true = Pinpoint |
| `PINPOINT_HEADING_FROM_HUB` | true | with the Pinpoint picked: true = heading from the Control Hub IMU, the pods only say how far it rolled; false = the Pinpoint's own heading |
| `PREVIEW_ROUTE` | true | the `@` that drives the planned route on the INIT map. false = only the dotted route |
| `PREVIEW_SPEED` | 3 | how many times faster than the plan the preview runs (29 s plan = about 10 s) |
| `STRAFE_FACTOR` | 0.9 (guess) | wheel encoders only: how much of a sideways move the wheels really make. Strafe 48 in. by the screen, measure with a tape, set measured / 48 |
| `X_POD_OFFSET_MM`, `Y_POD_OFFSET_MM`, `POD_KIND`, `X/Y_POD_DIRECTION` | see 1b | Pinpoint pods |
| `PARK_SPOT` | (14, 114) | where it parks: in the far lane with its side 5.5 in. inside the LOADING ZONE (tile A5 red, F2 blue: against our alliance wall, 11 in. deep). Before 2026-12-08 it was guessed in the far corner, which is the wrong tile |
| `HUB_LOGO`, `HUB_USB` | LEFT, UP | how the Control Hub is mounted: upright on the robot's left side, logo facing its left, USB ports up (photo of 2026-12-09). It said UP, FORWARD before, and the hub IMU was switched off in every run until then |

After changing any of these, build and install the app again.

---

## 9. Status

* Compiles against FTC SDK 12.0.0. First installed on the Control Hub 2026-12-06.
* Run on the real robot 2026-12-08: it kept realigning a robot that was already lined up (at START and before the 2nd shot). The alignment was changed that day (What Auto6 is, point 4). **The changed version is tested in the simulator only**: 296 matches, no wheel movement before the first volley in any of them, no midline crossing with normal noise.
* Also fixed 2026-12-08: the feeders ran the opposite way to TeleOp (now the same, `LEFT_FEEDER` / `RIGHT_FEEDER`); a robot with no Limelight never aimed; more room to the midline when it turns around or goes into a wall (`TURN_X` 54, `SHOT_X` 57); the time allowed for "cross + GARDEN" (10 s, really about 15 s).
* 2026-12-08, later: routes changed to the middle of the lanes, away from the FLOWERS (one on every wall) and the HIVE frame; no shot without a tag of the CELL; LOADING ZONE moved to tile A5 / F2; the heading is corrected on every wall. **Simulator only** (296 matches against the build before, FLOWERS added to the field): average 19.9 > 25.0 points, matches that touched a FLOWER 292 > 22 (all 22 with harsh noise), volleys into a CELL that was down 106 > 0, no midline crossing with normal noise and the right pick.
* **Not measured, and the routes depend on them:** where the FLOWERS really are and how far they reach (`WALL_KEEP`, `FLOWERS`, `FAR_SHOT_X`), the HIVE frame (`HIVE_BOX`), the robot's size (`ROBOT_HALF`, `ROBOT_SIDE`, 8.5 in. each = a 17 in. robot), the Pinpoint pods (1b). A robot that drifts to one side while driving: check the pods first with **Pinpoint Test** (push it 48 in. forward and 48 in. to its left by hand: X and Y must each go up by 48).
* 2026-12-09, measured on the robot by pushing it by hand: **the two pods were plugged into each other's ports on the Pinpoint** (the X port had the sideways pod). The Pinpoint took backing off the wall for a sideways slide, and the robot "corrected" sideways: that was the "moves too far to one side". The two cables were swapped at the Pinpoint that evening (X port = forward pod now), and pushed again each pod counted the other way round in its new port, so the settings are `X_POD_DIRECTION = FORWARD`, `Y_POD_DIRECTION = REVERSED`. Check on the Pods line in INIT after any re-plugging: forward one tile (intake end leading), X up by about 12,100; one tile to its left, Y up by about 12,100. **Until that check and one run on the wheel encoders pass (the run log compares the Pinpoint with the wheels), leave Auto6 on the wheel encoders (don't press CROSS).** Pinpoint Test needs the same two directions.
* 2026-12-09: positioning is a pick in INIT, CROSS (X): wheel encoders (the default now) or Pinpoint. **Simulator only**, 48 matches each with normal noise: wheel encoders 28.8 points on average and about 3 in. of position error, Pinpoint 34.9 points and 1 in. With the wheel encoders 6 of 72 normal-noise matches touched the midline by up to 1 in. at the far wall (the gap there is tight, see `FAR_SHOT_X`); `STRAFE_FACTOR` is a guess until measured.
* The camera's `CAMERA_HEIGHT` / `CAMERA_PITCH` are still guesses. If the Limelight's mount or tilt changed, the heights on the **Up** line change too: check that line in INIT against the real HIVE, and use SQUARE if it is wrong.
* Pinpoint pod offsets (1b), 2026-12-09: forward pod 79 mm left of the middle, sideways pod 176 mm behind it, fitted from run log 14's half turn (with the offsets at 0 the Pinpoint moved 13 in. in that turn and was 21 in. off at the GARDEN corner). Checked by run log 15 with the offsets in: in the half turn the wheels moved 1.18 in. and the Pinpoint 1.20 in., 2 mm left to correct. **Spin test, for after any change to the pods:** in INIT read the Pods line, turn the robot 5 full turns to its left by hand on the spot, read it again: with right offsets the Odometry X / Y come back; with the offsets at 0, X offset = -(change of X) / 625, Y offset = +(change of Y) / 625.
* 2026-12-10, run logs 18 and 19 (blue, opposite wall, wheel encoders, hub IMU still off): driving diagonally at the GARDEN corner the robot met the wall 7 to 10 in. before the corner and stayed there pushing, never reaching the POLLEN by the alliance wall; odometry was then set to "in the corner" anyway and was 7 to 10 in. wrong for the rest of the run (no CELL tags found afterwards, no shot). **Changed:** on the wall it now slides toward the alliance wall (`GARDEN_HOLD` 0.15 forward, `GARDEN_SLIDE` 0.5 sideways) until the Pinpoint's pods say it has stopped, at most `GARDEN_SLIDE_MAX` 2.5 s longer, and X is reset to the corner only then (with the Pinpoint picked: only if odometry agrees within `GARDEN_X_TRUST` 6 in.). The run log says which: `GARDEN corner: odometry reset to the corner (slid ... in.)` or `X kept`. Reworked the same evening after a review: it now drives **straight at the wall** 12 in. from the alliance wall (`GARDEN_CORNER`; the diagonal was why it met the wall early), "stopped" means the sideways pod moved less than `GARDEN_STILL_IN` 0.3 in. net over a 0.3 s window with at least `GARDEN_STILL_READS` 5 Pinpoint readings, and if the time runs out while it is still sliding X is taken from the pods (start of the slide minus the distance slid). **Simulator only so far.**
* 2026-12-09: **the Control Hub IMU was off in every run so far** (`HUB_LOGO` / `HUB_USB` said the hub lies flat; it stands upright). Every heading came from the wheels or the Pinpoint's own gyro, and where notes of that evening say "hub IMU" for logs 14 and 15 it was really the wheels' heading with the wall fixes. Set to LEFT / UP now. **Check in INIT: the Heading line shows hub tilt near 0 0, and during a run it says `from the hub IMU`, not `hub IMU OFF`.** Not yet run on the robot.
* 2026-12-09, run logs 14 and 15 (driven on the wheel encoders, the Pinpoint logged alongside): **the robot really drifts backward when it strafes** (6 to 8 in. on the 35 in. lane leg), and the wheels cannot see it. In log 15 it reached the GARDEN wall early, the wheels crept on for 4 s ("line TIMED OUT after 5.29 s") and AUTO ended before the second volley and the park. The pods saw the wall at once. With the pods + the hub IMU heading that run would have been 1.7 in. off at the GARDEN corner after 250 in. of driving; the wheels were 7.6 in. off. **Not yet driven on the robot with the Pinpoint picked.**
