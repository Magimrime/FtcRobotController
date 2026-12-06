# Auto6 Limelight: operation manual

## Quick start (1 minute)

For a driver who has never run it. The same steps are on the one-page card below: share the image
[`AUTO6_QUICK_CARD.png`](AUTO6_QUICK_CARD.png) with the drive team.

![Auto6 driver card](AUTO6_QUICK_CARD.png)

1. **Place the robot** on one of the 4 start tiles (map on the card): **intake flat against the wall**, camera and launcher **facing our HIVE**, launcher **pointed straight back**, **4 POLLEN** loaded.
2. **INIT**: Driver Hub ▸ AUTONOMOUS ▸ **Auto6 Limelight** ▸ **INIT**. Hands off the robot for 1 second.
3. **Pick** on either gamepad:
   * **CIRCLE** = RED, **TRIANGLE** = BLUE
   * **dpad down** = NEAR-WALL spot (red C1, blue D6), **dpad up** = FAR-WALL spot (red C6, blue D1)
   * **SQUARE** = which CELL is up: CAMERA (the camera decides) → NEAR → FAR
4. **Check** the Driver Hub screen:
   * The top line, e.g. `>> RED | NEAR-WALL SPOT C1 | NEAR CELL UP <<`, and the map under it match the field.
   * **Camera** starts with **OK**. A WARNING: check the alliance and the tile.
   * **Up** says **CAN'T TELL** or the wrong CELL: press **SQUARE** until it shows the CELL that is really up.
   * **Odometry** says **PINPOINT READY** (WHEELS also works, just less exact).
5. **START**, hands off. **STOP** stops it at any time. TeleOp is selected for you afterwards.

Everything below is detail: setup, what the robot does, and what each message means.

---

## What Auto6 is

OpMode on the Driver Hub: **Auto6 Limelight** (AUTONOMOUS list). Code: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auto6.java`.

Auto6 is Auto5 (the run-tested camera auto) with three changes:

1. It uses the **Limelight 3A** to see the HIVE, instead of the webcam.
2. The **turret does not move**. `turretspinner` is held still with the brake on, and the robot turns its whole body to aim.
3. The **goBILDA Pinpoint** tracks where the robot is. If the Pinpoint is missing or acts up, the drive-wheel encoders and the Control Hub IMU take over, as in Auto5.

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
| `limelight` | Limelight 3A (Scan finds it as an Ethernet Device) | recommended (without it the robot runs the route blind) |
| `pinpoint` | I2C device, type **goBILDA Pinpoint Odometry Computer**, on the I2C port its cable plugs into | recommended (without it the robot uses the wheels, as Auto5) |
| `turretspinner` | turret motor | optional (if it is there, Auto6 brakes it and keeps it still) |

Ports are listed in `TeamCode/HARDWARE_CONFIG.md`. The `biobuzz` config in the repo does **not** have `pinpoint` yet, so add it on the Driver Hub.

### 1b. Pinpoint pod settings

1. Run **Pinpoint Test**.
2. Push the robot **forward** by hand: the X count must go up. Push it **to its left**: the Y count must go up. If one goes the wrong way, flip that direction in Pinpoint Test.
3. Measure the pod offsets and check the pod kind (4-bar or swingarm), as described in Pinpoint Test.
4. Copy the five values from `PinpointTest.java` to the same names in `Auto6.java`, so the two files match:

| Constant in Auto6.java | Now | Set it to |
|---|---|---|
| `X_POD_OFFSET_MM` | 0 (not measured) | from Pinpoint Test |
| `Y_POD_OFFSET_MM` | 0 (not measured) | from Pinpoint Test |
| `POD_KIND` | `goBILDA_4_BAR_POD` | 4-bar or swingarm, the pods on the robot |
| `X_POD_DIRECTION` | `FORWARD` | what works in Pinpoint Test |
| `Y_POD_DIRECTION` | `FORWARD` | what works in Pinpoint Test |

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
* [ ] Limelight cable in, light on.
* [ ] Place the robot on its start spot: **front (intake) pressed against the wall**, back (camera and launcher) facing our HIVE, square to the wall.

| Start spot | Red tile | Blue tile | Front pressed on |
|---|---|---|---|
| NEAR-WALL (dpad down) | C1 | D6 | red: audience wall, blue: wall opposite the audience |
| FAR-WALL (dpad up) | C6 | D1 | red: wall opposite the audience, blue: audience wall |

There is no side-wall start.

---

## 3. INIT: pick, check, wait

Select **Auto6 Limelight** and press **INIT**. **Don't touch the robot for about a second** after INIT, because the Pinpoint calibrates its IMU then.

### Buttons (either gamepad, REV gamepad symbols)

| Button | Does |
|---|---|
| **CIRCLE** | RED alliance |
| **TRIANGLE** | BLUE alliance |
| **dpad down** | NEAR-WALL start spot |
| **dpad up** | FAR-WALL start spot |
| **SQUARE** | which CELL is up: CAMERA → NEAR → FAR → CAMERA ... |

If nothing is pressed, Auto6 uses RED, NEAR-WALL, CAMERA. (On an Xbox-style gamepad the same buttons are B, Y and X.)

### Which CELL is up (SQUARE)

* **CAMERA** (default): the Limelight decides from what it sees in INIT.
* If the **Up** line says **CAN'T TELL**, or you can see the HIVE and the camera's answer is wrong: press **SQUARE** until it shows the CELL that is really up.
* This matters most on the **near-wall spot with the FAR CELL up**. From there the camera often sees no tags, and without your pick it shoots the near CELL, which is down. In the simulator that scores 8 points; picking FAR scores 28.

### The INIT screen

Example: red alliance, near-wall spot, near CELL up.

```
######## AUTO6 LIMELIGHT + PINPOINT ########
>> RED  |  NEAR-WALL SPOT C1  |  NEAR CELL UP <<
 +WALL OPPOSITE AUDIENCE--+
R|         .F             |B
R|  L.......              |B
R|         .              |B
R|         ..             |B
R|          .             |B
R|        ddddhhhh        |B
R|        UUUUhhhh        |B
R|          .             |B
R|          .             |B
R|   ........             |B
R| ...      .             |B
R|.G....... v             |B
 +--------AUDIENCE--------+
R red wall  B blue wall  RED = us   N F start spots
^ robot (points where the intake faces)  U/d our CELL up/down
h their HIVE  G GARDEN  L park  . route
   CIRCLE red / TRIANGLE blue    dpad: down NEAR spot, up FAR spot
   SQUARE up CELL: [CAMERA] near  far   (the camera sees it)
CHECK: robot on tile C1, front on the AUDIENCE wall, back to the RED HIVE
PLAN: shoot near > GARDEN > cross > shoot far > park (about 25.7 s)
Camera : OK: RED AUDIENCE straight behind, 53 in.: matches RED, NEAR-WALL SPOT
Limelight : connected, 46 pictures a second
Camera setup : slot 1 is AprilTags, tag size 82.55 mm: OK (nothing written)
Up : near 3 tags 30.6 in. up | far 4 tags 9.8 in. up -> NEAR CELL UP
Odometry : PINPOINT READY, 1491 readings a second
Pods : X 0  Y 0 (push it forward: X goes up; to its left: Y goes up)
Turret : OFF: held still (brake). Point the launcher straight back.
Heading : -90.0 deg (start 270)   hub tilt +0 +0 (flat floor: 0 0)
```

Check from top to bottom:

1. **`>>` line**: alliance, start spot and tile, and the CELL it thinks is up. These must match the field.
2. **Map**: the whole field as the audience sees it (audience at the bottom, red wall on the left). `v ^ < >` is the robot, `U` / `d` our CELL up / down, `h` their HIVE, `G` GARDEN, `L` park, `.` the route it will drive. Check it against the real field.
3. **CHECK**: where the robot must stand. Compare with the robot.
4. **PLAN**: the steps and the time they should take.
5. **Camera**: should start with **OK**. A **WARNING** means check the alliance and the spot (section 6).
6. **Odometry**: should say **PINPOINT READY**.
7. **Turret**: should say **OFF: held still**.
8. **Heading** and **hub tilt**: on a flat floor the tilt is `+0 +0`.

Changing the alliance or the spot resets the robot's position to that spot, so you can pick in any order.

---

## 4. What the robot does after START

The plan depends on the start spot and which CELL is up. Times are estimates.

| Start spot | CELL up | Plan |
|---|---|---|
| NEAR-WALL | near | shoot near > GARDEN > cross > shoot far > park (25.7 s) |
| NEAR-WALL | far | cross > shoot far > cross + GARDEN > shoot near > LEAVE (25.7 s) |
| FAR-WALL | far | shoot far > cross + GARDEN > shoot near > park (25.2 s) |
| FAR-WALL | near | cross > shoot near > GARDEN > cross > shoot far > LEAVE (28.2 s) |

During the run:

* Before each volley the camera checks that the CELL behind is up. **If it is down, the robot does not shoot.** It crosses to the other CELL instead (and back again at most once).
* After a volley it looks again to see if the HIVE tipped. If it did, the other CELL is up and the robot goes there next. If it did not, it shoots the same CELL again after the GARDEN.
* The camera changes the plan only when two looks agree. If the camera gets no pictures, the robot follows the plan and assumes each volley tipped the HIVE.
* **Clock rule**: before each step it checks that the step still fits in the 30 s. If not, it skips to the end and parks or does LEAVE.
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
| Camera | `NO PICTURES from the Limelight yet` | Check its cable and power. Wait a few seconds after INIT. Without pictures it runs blind. |
| Camera | `the Limelight is NOT on slot 1` | Set the Limelight to pipeline 1 (AprilTags) on its web page. |
| Camera | `no HIVE tags in view` | Normal on some spots when the CELL behind is down. Check that the robot faces our HIVE, and set SQUARE by hand. |
| Camera | `WARNING: it sees mostly the BLUE/RED HIVE. Is RED/BLUE right?` | Check the alliance (CIRCLE / TRIANGLE). It can also show when the CELL behind is down; if the alliance is right, set SQUARE by hand. |
| Camera | `WARNING: ... is straight behind. Is the start spot right?` | Check the spot (dpad) and that the robot stands on the right tile. |
| Camera | `no CELL straight behind` | The robot is off its tile or not square. Re-place it. |
| Camera setup | `FIXED to AprilTags, 82.55 mm` | Fine. Auto6 fixed slot 1 for you. |
| Camera setup | `did NOT stick` | Fix slot 1 on the Limelight's page (AprilTags, tag size 82.55 mm). |
| Limelight | `tags WITHOUT 3D: turn 3D on in its pipeline` | It still aims with those tags but can't correct its position from them. Turn 3D on in the pipeline. |
| Up | `CAN'T TELL` | Press SQUARE to pick the CELL that is up. |
| Odometry | `WHEELS + IMU (no "pinpoint" in the configuration...)` | Add `pinpoint` to the Robot Configuration (1a). |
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
| `PIPE_TAGS` | 1 | Limelight slot with the AprilTag pipeline |
| `FIX_PIPELINE` | true | false = never write to the Limelight, only report what is wrong |
| `CAMERA_BACK`, `CAMERA_HEIGHT`, `CAMERA_PITCH` | 8 in., 8 in., 15 deg (guesses, not measured) | where the Limelight sits: behind the robot's middle, above the floor, tilted up |
| `X_POD_OFFSET_MM`, `Y_POD_OFFSET_MM`, `POD_KIND`, `X/Y_POD_DIRECTION` | see 1b | Pinpoint pods |
| `PARK_SPOT` | (14, 131) | where it parks in the LOADING ZONE |
| `HUB_LOGO`, `HUB_USB` | UP, FORWARD | how the Control Hub is mounted |

After changing any of these, build and install the app again.

---

## 9. Status

* Compiles against FTC SDK 12.0.0. Installed on the Control Hub 2026-12-06.
* Tested in the simulator (`sim/`, `./sim/run-sim.sh matrix suite=auto6` and `suite=pinpoint`). **Not yet run on the real robot.**
* Pinpoint pod offsets are not measured yet (1b).
