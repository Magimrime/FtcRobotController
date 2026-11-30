# Robot hardware config (FTC 33498)

These are the device names the OpModes look up in the hardware map. Each name must match exactly,
lowercase. Every device has one specific port. No ranges.

## Configs on the Control Hub (serial `d92e27a46d311a7c`, checked 2026-11-21 20:04)

| Config on the hub | What it is | Repo copy |
|---|---|---|
| `biobuzz` | **The full robot**, every device. Pushed by adb at 20:04. Not activated yet: do it on the Driver Hub. | `TeamCode/hardware-config/biobuzz.xml` |
| `turrettest` | Jin's own test config, made on the Driver Hub at 19:59 and currently active: `flywheel` Control Hub motor 0, `turretspinner` Control Hub motor 1, `imu`. No Expansion Hub in it. Left untouched. | `TeamCode/hardware-config/backup/turrettest-from-hub-2026-11-21.xml` |
| `testturret` | The 4-motor config pushed earlier. Jin deleted it from the hub at 19:59. | `TeamCode/hardware-config/backup/testturret-deleted-from-hub-2026-11-21.xml` |

To use the full robot: Driver Hub, **Configure Robot**, pick `biobuzz`, **Activate**.

## `biobuzz`: every device, one port each

Where "Source" says "Jin", the port came from Jin's words, not from the code. Line numbers are in
`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` as of 2026-11-21.

| Config name | Type in Configure Robot | Hub | Port | Direction (set in code) | Source of the port |
|---|---|---|---|---|---|
| `flywheel` | Motor: GoBILDA 5202/3/4 series | Control Hub | motor 0 | FORWARD | Jin (Control Hub motor 0 = flywheel). It was `turret` on Expansion Hub motor 1: TeleOp.java:70, RobotHardwareTest.java:35, RPMTest.java:36 |
| `turretspinner` | Motor: GoBILDA 5202/3/4 series (model is Jin's pick in `turrettest`) | Control Hub | motor 1 | FORWARD (untested) | Jin; same in his `turrettest` |
| `bottomleft` | Motor: GoBILDA 5202/3/4 series | Control Hub | motor 2 | REVERSE (TeleOp.java:84) | Code gives only "Control Hub motor ports 0-3" for the four wheels (TeleOp.java:67, RobotHardwareTest.java:33, OdometryTest.java:55). 0 and 1 now belong to flywheel and turretspinner, so the two bottom wheels take 2 and 3 in the order the comment lists them |
| `bottomright` | Motor: GoBILDA 5202/3/4 series | Control Hub | motor 3 | REVERSE (TeleOp.java:85) | Same as `bottomleft` |
| `leftfeeder` | Continuous Rotation Servo | Control Hub | servo 0 | FORWARD (RobotHardwareTest.java:51) | TeleOp.java:68, RobotHardwareTest.java:36, RPMTest.java:39 |
| `imu` | REV internal IMU (BHI260AP) | Control Hub | I2C bus 0, port 0 | n/a (mount: logo UP, USB FORWARD, OdometryTest.java:91) | OdometryTest.java:56 ("built into the Control Hub"); Jin's `turrettest` has it as bus 0 port 0 |
| `mainmotorintake` | Motor: GoBILDA 5202/3/4 series | Expansion Hub (address 2) | motor 0 | FORWARD (RobotHardwareTest.java:50) | TeleOp.java:69, RobotHardwareTest.java:34, RPMTest.java:38 |
| `topleft` | Motor: GoBILDA 5202/3/4 series | Expansion Hub (address 2) | **motor 1** | REVERSE (TeleOp.java:82) | **Not in the code.** The code has it on the Control Hub (range 0-3). Jin moved it to the Expansion Hub without a port number. Motor 0 is the intake (code), so I used the next free ones |
| `topright` | Motor: GoBILDA 5202/3/4 series | Expansion Hub (address 2) | **motor 2** | FORWARD (TeleOp.java:83) | **Not in the code.** Same as `topleft` |
| `rightfeeder` | Continuous Rotation Servo | Expansion Hub (address 2) | servo 0 | REVERSE (TeleOp.java:136) | TeleOp.java:71, RobotHardwareTest.java:37, RPMTest.java:40 |
| `servosiphon` | Continuous Rotation Servo | Expansion Hub (address 2) | servo 1 | REVERSE (TeleOp.java:137) | TeleOp.java:72, RobotHardwareTest.java:38, RPMTest.java:37 |
| `limelight` | Ethernet Device (Limelight 3A) | Control Hub blue USB 3.0 port | IP 172.29.0.1 | n/a | TeleOp.java:73 (USB 3.0 port); the IP is the one the code uses, TeleOp.java:366 |

## Clashes caused by the new wiring, and how they were settled

1. **topleft and topright moved to the Expansion Hub.** The code has them on Control Hub motors 0 and 1,
   which are now `flywheel` and `turretspinner`, so that part is clean. On the Expansion Hub, motor 0 is the
   intake (code), so topleft cannot take motor 0 as the earlier `testturret` file and the plan comments in
   the first turret test OpMode (since replaced by `TestTurretBlue.java` / `TestTurretRed.java`) had it.
   They got motors 1 and 2 (motor 1 is the one the old `turret` flywheel
   left free). **These two numbers are my choice, not the code's: if the cables are in other ports, say which.**
2. **Control Hub motors 2 and 3** are the two bottom wheels, by the listing order in the code's comment. If the
   left and right bottom wheels are swapped, they spin the wrong way round on the robot.
3. **`turret` is now `flywheel`.** TeleOp.java:126, Auto1.java:31, Auto2.java:356, Auto3.java:763,
   Auto4.java:1050, RPMTest.java:83 and RobotHardwareTest.java:86 still look up `turret`, so with `biobuzz`
   active they stop at INIT ("turret" not found) until that one word is changed to `flywheel`. The
   turret test OpModes `testturretblue` (`TestTurretBlue.java`) and `testturretred` (`TestTurretRed.java`)
   already use the new names.

## Needed before `biobuzz` works

- **The Expansion Hub must be connected and powered.** Jin's scan on 2026-11-21 found only the Control Hub
  (module 173), so no Expansion Hub was on this hub then. `biobuzz` expects it on the RS-485 cable at address 2
  (the factory default, the same as the older `testbench` config). With it missing the Robot Controller reports
  Expansion Hub 2 as not found.
- **Limelight:** the config finds it by IP address (172.29.0.1), so it needs no scan. The serial number in the
  file (`EthernetOverUsb:eth0:172.29.0.1`) is a placeholder in the SDK's format because the Limelight was not
  plugged in. If the Driver Hub shows a second Limelight after Scan, delete the old one.
- The XML tags were copied from what the SDK itself wrote into the hub log (motors, servos, IMU) and from the
  SDK classes (Limelight). The Driver Hub has not been seen opening `biobuzz` yet.

## Notes

- **Required vs optional.** Auto4 and Odometry fail at INIT if `imu` is missing. Auto4 also fails at INIT if
  `limelight` is missing. Auto2, Auto3 and OdometryTest keep running without `imu`, and Auto3 keeps running
  without `limelight`.
- **Servos must be "Continuous Rotation Servo".** The code drives all three servos as CRServo.
- **Motor model mostly doesn't matter for the code.** The flywheel RPM is calculated from 28 ticks per turn in
  the code, not from the config. The drive odometry uses 537.7 ticks per turn with 96 mm wheels.

## Where configs live

Robot configurations are XML files in `/sdcard/FIRST/` on the Control Hub (not in a `config` subfolder).
Push one with `adb -s <Control Hub serial> push <file>.xml /sdcard/FIRST/`, then activate it from the
Driver Hub. Back up any XML there first with `adb pull`; the Driver Hub can also delete or overwrite them.
