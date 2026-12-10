# Camera config (FTC 33498)

Everything the code sets up on the camera, and what each setting is good for.
Checked against Auto3, Auto4, CameraDetection and TeleOp on 2026-11-21. Tag slot brightness
(exposure, gain, black level) changed on 2026-12-10: it is now tuned on the camera with Camera
Detection's TAG TUNER, and no OpMode writes it at INIT any more.

## The camera

| What | Value | Where it is in the code |
|---|---|---|
| Camera | Limelight 3A | |
| Config name | `limelight` (Ethernet Device, appears after Scan) | `CAMERA_NAME` in Auto3, Auto4, TeleOp |
| Plugged into | Control Hub blue USB 3.0 port (also powers it) | |
| Mounted | On the BACK, next to the launcher, looking the way the launcher shoots. It can't turn. | |
| Behind the robot's middle | 8 in. (guess, measure it) | `CAMERA_BACK` in Auto3 and Auto4 |
| Height above the floor | 8 in. (guess, measure it) | `CAMERA_HEIGHT` in Auto4 |
| Tilted up | 15 deg (guess, measure it) | `CAMERA_PITCH` in Auto3 and Auto4 |
| Angle of view | 54.5 deg wide, 42 deg high | `CAMERA_HFOV`, `CAMERA_VFOV` in Auto4 and CameraDetection |
| Picture | 640 x 480 | not set by the code |

Because the camera looks backward, everything the code shows on the Driver Hub is already turned into
the ROBOT's left and right.

## The slots (Limelight "pipelines")

The Limelight can only look for one thing at a time. Each thing has its own numbered slot, and the
settings of every slot are stored on the camera itself, so they stay after a power cycle. The code
writes most of them at INIT. The Limelight web page can change them too, but the code writes its own
numbers again at the next INIT. The exception is the brightness of the tag slot (exposure, gain, black
level): no OpMode writes it, so whatever was last set (TAG TUNER or web page) stays.

| Slot | Type | Looks for | Set up by | Used by |
|---|---|---|---|---|
| 0 | color (`pipe_color`) | nothing: it is the plain color picture | Auto4 | Auto4 finds the balls in this picture itself. TeleOp shows it on the Camera Stream. |
| 1 | AprilTags (`pipe_fiducial`) | the HIVE tags | Auto3, Auto4, CameraDetection (the same numbers) | Auto3 aim check, Auto4 aiming, CameraDetection TAGS look |
| 2 | color | YELLOW POLLEN | CameraDetection | CameraDetection YELLOW look |
| 3 | color | RED NECTAR | CameraDetection | CameraDetection RED look |
| 4 | color | BLUE NECTAR | CameraDetection | CameraDetection BLUE look |
| 5 to 9 | | free | | |

The picture of an AprilTag slot is always black and white. Only color slots give a color picture.

### Slot 1: AprilTags

| Setting | Value | Constant | What it does |
|---|---|---|---|
| Tag size | 82.55 mm (3.25 in.) | `fiducial_size` in setUp | Must match the real tags, or every distance is wrong. |
| Exposure | on the camera (was 1500 = 15 ms until 2026-12-10) | none: Camera Detection TAG TUNER, dpad up / down | How long each picture is lit, in 0.01 ms. Higher = brighter, but blurrier when the robot moves. |
| Gain | on the camera (was 30) | none: TAG TUNER, R1 / L1 | Brightens the picture electronically. Higher = brighter but grainier. Grain makes tags harder to find. |
| Black level | on the camera | none: TAG TUNER, R2 / L2 | Higher = darker shadows. Limelight says 0 for AprilTags. |
| Detector downscale | 1 | `TAG_DOWNSCALE` (Auto3, turret tests); TAG TUNER SQUARE to try others | See below. Auto3 and the turret tests set it back to 1 at INIT. |

**Detector downscale** is how much the camera shrinks the picture before it searches it for tags.

| Downscale | Range | Pictures a second (measured on our robot) | Good for |
|---|---|---|---|
| 1 (now) | longest: about twice as far, or as sideways, as 2 | about 45 | Standing still and aiming at a CELL. This is what all our OpModes do. |
| 2 (what slot 1 had before) | about half of 1 | about 56 | Reading tags while driving fast, where more pictures a second matter more than range. |
| 3, 4 | shorter still | more | Not useful for us. |

With downscale 2, the CELL tags at about 64 in. were only about 34 pixels wide and some were missed
(2026-11-21). With 1, both a red and a blue CELL were found in the same picture.

**The HIVE tags** (from the SDK's BIOBUZZ tag list): family 36h11, 3.25 in., 4 in a row under each CELL.

| CELL | Tag IDs | Who shoots at it |
|---|---|---|
| RED SCORING | 30, 31, 32, 33 | |
| RED AUDIENCE | 34, 35, 36, 37 | red alliance (start against the audience wall) |
| BLUE AUDIENCE | 38, 39, 40, 41 | |
| BLUE SCORING | 42, 43, 44, 45 | blue alliance (start against the back wall) |

No tag filter is set on the camera, on purpose. The code takes the CELL that is straight behind the
robot (within `AIM_MAX` 10 deg and `FAR_CELL` 65 in. in Auto3), so other CELLS in the picture don't
confuse it.

### Slot 0: color picture (Auto4, TeleOp)

| Setting | Value | Constant |
|---|---|---|
| Exposure | starts at 1500, Auto4 raises it in INIT up to 3300 when the picture is too dark | `START_EXPOSURE`, `MAX_EXPOSURE` (Auto4) |
| Gain | 30 | `GAIN` (Auto4) |
| Black level | 0 | in Auto4 setUp |
| Picture shown | the camera picture, not a threshold picture | `img_to_show` 0 in Auto4 setUp |

### Slots 2 to 4: ball colors (CameraDetection)

From the color table `COLORS` at the top of CameraDetection.java. Exposure and gain are
`COLOR_EXPOSURE` and `COLOR_GAIN`, which start equal to the tag slot's 1500 and 30.

| Slot | Ball | Hue | Saturation | Value (brightness) | Ball size |
|---|---|---|---|---|---|
| 2 | YELLOW POLLEN | 20 to 35 | 100 to 255 | 100 to 255 | 2.8 in. |
| 3 | RED NECTAR | outside 10 to 170 (red is at both ends) | 120 to 255 | 80 to 255 | 3.6 in. |
| 4 | BLUE NECTAR | 100 to 125 | 100 to 255 | 60 to 255 | 3.6 in. |

These are starting guesses. How to tune them is at the top of CameraDetection.java.

## Which OpMode for what

| I want to... | Use |
|---|---|
| See what the camera sees before a match | TeleOp, INIT, then menu > Camera Stream (slot 0, color) |
| Check which HIVE tags the camera finds | Camera Detection: INIT, dpad right once ("Look: TAGS only"), then Camera Stream. Found tags get a green box with their number. |
| Tune a ball color | Camera Detection: dpad to that color, then the Limelight web page |
| See the camera's stored settings | Camera Detection: dpad to the look, then TRIANGLE |
| Fix tags that are in the picture but not found | Camera Detection (starts on TAGS): read the Picture and TAG CHECKS lines, then CROSS (finds the best brightness by itself). See "Tags in the picture but not found" below. |
| Check the aim before a match | Auto3 INIT: the "Camera" line says the CELL, distance and whether it will turn |

**Reading the Camera Stream:** it is one picture per tap. The two small green numbers in the top left
corner are pictures a second and, under it, the slot the picture came from (1 = tags). On Camera
Detection's ALL look, most pictures come from a color slot and show no tag boxes, so pick one look first.
The gamepad doesn't work while the Camera Stream is open.

**The Limelight web page:** plug the camera's USB cable into a laptop instead of the Control Hub and open
http://limelight.local:5801 (or http://172.29.0.1:5801). Plug it back into the Control Hub afterwards.

## Tags in the picture but not found

Camera Detection, INIT. It starts on the TAGS look with the TAG TUNER on. Put the robot still, a CELL
in view. Close the Camera Stream first: the gamepad does nothing while it is open.

1. **Read the `Camera:` line.** It must say `from slot 1 (AprilTags)`. If it says `color`, the camera is on
   a color slot (TeleOp puts it on slot 0 for its Camera Stream) and can't find tags at all.
2. **Read `TAG CHECKS`.** Wrong tag family (must be 36h11), an ID filter, slot 1 not an AprilTag slot,
   or **NO 3D** (tags found but without a 3D position, so no distance: Full 3D is off, seen on our robot
   on 2026-12-09). Fix those first, brightness won't help. Camera Detection's INIT turns Full 3D on
   when it finds the camera's setting for it; otherwise the web page does it.
3. **Read `Picture:`.** TOO DARK = even the whites of the picture are grey. TOO BRIGHT = even the blacks are.
4. **Press CROSS.** It tries 9 brightness settings (under 20 s), counts the tags at each and keeps the
   middle of the best ones, saved on the camera. Or step by hand: dpad up / down exposure, R1 / L1 gain,
   R2 / L2 black level, CIRCLE undo.
5. **Read `camera found:`** under HIVE TAGS. It lists every tag the camera itself found and how many
   pixels wide the smallest was. Under about 20 px tags get missed: go closer, downscale 1.

If CROSS says "NO TAG at any brightness", the brightness is not the problem: see TAG CHECKS, the
distance (pixel width), the angle, and that the tags are flat and not shiny under the lights.

**The same on the Limelight web page** (laptop, camera's USB cable, http://limelight.local:5801):
pick pipeline 1 ("tags") at the top. Input tab: Exposure (raise until the tags' white is white, not
grey), Black Level Offset 0, Sensor Gain (raise if the longest exposure is still too dark). Standard
tab: Family 36h11, ID Filters empty, Detector Downscale 1, marker size 82.55. Advanced tab: Full 3D on
(without it tags have no 3D position, so no distance). The picture on the page
shows a green box on every tag found, so you can watch it while you move the sliders. Since 2026-12-10
no OpMode overwrites exposure, gain or black level, so what you set there stays.

## Things to try if tags are still missed

1. **More light on the tags.** The pictures are grainy. Better light lets you lower the gain.
2. **Lower gain, higher exposure** (for example gain 15, exposure 3000) for a cleaner picture. Fine while
   the robot stands still, blurry while it moves.
3. **Bigger picture (1280 x 960)** roughly doubles the range again, but gives only about 20 pictures a
   second. The code doesn't set the picture size yet. After changing it, check the distance on the
   Driver Hub against a tape measure.

## Not confirmed yet

- The names the code uses for camera settings (`fiducial_resdiv`, `img_to_show`, `hue_min` ...) are
  best guesses. The SETUP lines of Camera Detection say whether the camera took each one. The drop from
  about 56 to 45 pictures a second suggests `fiducial_resdiv` works.
- `CAMERA_BACK`, `CAMERA_HEIGHT`, `CAMERA_PITCH` are guesses. Measure them.
- `AREA_FULL` and `BLOB_UP` in CameraDetection (ball size unit and up/down sign) are not checked.
- The 640 x 480 picture size is the Limelight 3A's normal setting, not something the code sets or reads.
