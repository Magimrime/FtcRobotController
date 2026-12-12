package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/*
 * Park: the simplest AUTO. It replaces Auto2 (Jin, 2026-12-12: "just moves to the right a little ...
 * and parks"). No camera, no shooting: only the four drive wheels move.
 *
 * START: in the very corner of the field nearest our LOADING ZONE, touching both walls.
 *   red:  red alliance wall + OPPOSITE WALL corner (tile A6). The LOADING ZONE is the next tile, A5.
 *   blue: blue alliance wall + AUDIENCE WALL corner (tile F1). The LOADING ZONE is the next tile, F2.
 *   Normal way round: LAUNCHER end on our alliance wall, intake facing the field (the robot looks the same
 *   way as the drivers). SQUARE in INIT switches to "INTAKE on the wall" if the team places it that way.
 *
 * WHAT IT DOES after START:
 *   1. waits WAIT_SECONDS (0 = goes at once),
 *   2. slides PARK_INCHES to the DRIVERS' RIGHT along the alliance wall, into the LOADING ZONE,
 *   3. drives OFF_WALL_INCHES straight out from the alliance wall, and stops there.
 *
 * POINTS: PARK 5 (at least partly in the LOADING ZONE at the end of AUTO) and LEAVE 3 (not touching the
 * field wall at the end of AUTO). Step 3 is only there for LEAVE: the zone is about 11 in. deep, so 3 in.
 * out still leaves the robot well inside it.
 *
 * WHY 24 IN.: along our alliance wall the LOADING ZONE starts one tile (24 in.) from the corner (tile A5
 * for red). The robot is about 17 in. wide, so in the corner its right side is about 7 in. short of the
 * zone. After one tile the whole robot sits on the LOADING ZONE tile. It still scores if the slide comes
 * out up to ~15 in. short or ~20 in. long, so wheel slip doesn't matter much.
 *
 * MOVING: wheel encoders only (no Pinpoint). The hub IMU holds the heading if it is mounted the way
 * HUB_LOGO / HUB_USB say. While sliding it pushes gently toward the wall (WALL_PUSH), because this robot
 * drifts backward when it strafes; pressed on the wall it slides straight along it.
 */
@Autonomous(name = "Park", group = "Robot", preselectTeleOp = "TeleOp")
public class Park extends LinearOpMode {

    // ================================================================ KNOBS (change these)

    static final double PARK_INCHES = 24;     // how far it slides along the alliance wall. 24 = one tile.
    static final double OFF_WALL_INCHES = 3;  // then this far out from the wall (0 = stays on it: no LEAVE points)
    static final double WAIT_SECONDS = 0;     // wait after START before moving, e.g. to let a partner go first

    // Mecanum wheels slip when they slide sideways, so the robot really moves less than the wheels count.
    // STRAFE_FACTOR = real slide / what the wheels count (a guess until measured). To measure: run Park,
    // tape how far it really slid (S inches), then STRAFE_FACTOR = 0.9 * S / 24.
    static final double STRAFE_FACTOR = 0.9;

    static final double SLIDE_POWER = 0.4, OFF_WALL_POWER = 0.3;  // gentle: accuracy over speed, there is time
    static final double MIN_POWER = 0.12, SLOW_INCHES = 6;      // eases off over the last few inches
    static final double WALL_PUSH = 0.08;                       // toward the wall while sliding (backward drift)
    static final double HEADING_GAIN = 0.02, MAX_HEADING_FIX = 0.2;  // turn power per degree off, and its cap
    static final double INCH_PER_TICK = Math.PI * 96 / 25.4 / 537.7;  // 96 mm wheels, 537.7 ticks a turn

    // How the Control Hub sits on the robot (Jin's photo, 2026-12-09): upright on the robot's left side,
    // REV logo facing the robot's LEFT, USB ports UP.
    static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.LEFT;
    static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB = RevHubOrientationOnRobot.UsbFacingDirection.UP;

    // ================================================================ STATE

    DcMotor[] wheels;  // FL, FR, BL, BR (same names and directions as TeleOp)
    final int[] startTicks = new int[4], ticks = new int[4];
    final double[] power = new double[4];
    IMU imu;               // null = no 'imu' in the config
    boolean imuOk;         // false = IMU not trusted (tilted reading in INIT, or crazy heading mid-drive)
    double heading;        // degrees turned left since START (0 when the IMU is off)
    String imuNote = "";
    boolean intakeOnWall = false;  // SQUARE in INIT
    String doing = "INIT";
    double slid, offWall;          // inches done so far, for the screen

    @Override
    public void runOpMode() {
        setUp();
        boolean squareWas = false;
        while (opModeInInit()) {
            boolean square = gamepad1.x || gamepad2.x;  // SQUARE on the REV / PlayStation pads
            if (square && !squareWas) {
                intakeOnWall = !intakeOnWall;
            }
            squareWas = square;
            checkImu();
            showInit();
        }
        if (isStopRequested()) {
            return;
        }

        if (imuOk) {
            imu.resetYaw();  // heading 0 = the way it was placed, square to the wall
        }
        ElapsedTime clock = new ElapsedTime();
        while (opModeIsActive() && clock.seconds() < WAIT_SECONDS) {
            doing = String.format("waiting %.0f of %.0f s", clock.seconds(), WAIT_SECONDS);
            show();
        }

        // Drivers' right: the robot's right when the launcher is on the wall, its left when the intake is.
        // Out from the wall: forward when the launcher is on the wall, backward when the intake is.
        double way = intakeOnWall ? -1 : 1;
        boolean slideOk = drive("sliding into the LOADING ZONE", 0, way, PARK_INCHES, SLIDE_POWER, -way * WALL_PUSH);
        String slideNote = doing;
        boolean offOk = true;
        if (OFF_WALL_INCHES > 0) {  // even after a blocked slide: off the wall still scores LEAVE
            pause(0.2);
            offOk = drive("coming off the wall", way, 0, OFF_WALL_INCHES, OFF_WALL_POWER, 0);
        }
        stopWheels();
        if (!slideOk) {
            doing = slideNote;
        } else if (offOk) {
            doing = String.format("PARKED: slid %.1f in., %.1f in. off the wall", slid, offWall);
        }
        while (opModeIsActive()) {  // keeps the screen up until AUTO ends
            show();
        }
    }

    // ================================================================ DRIVING

    /**
     * Drives `inches` one way, holding heading 0. forward / right say which way (one of them +1 or -1),
     * push adds a constant forward power (toward the wall while sliding). Distance = the average of the
     * wheels' counts, so a wheel counting backward or a dead encoder doesn't matter. Stops early (false)
     * if the encoders don't count at all, if it is blocked, or if it takes far too long.
     */
    boolean drive(String what, double forward, double right, double inches, double maxPower, double push) {
        doing = what;
        boolean sideways = right != 0;
        for (int i = 0; i < 4; i++) {
            startTicks[i] = wheels[i].getCurrentPosition();
        }
        ElapsedTime timer = new ElapsedTime(), stuck = new ElapsedTime();
        double furthest = 0;
        while (opModeIsActive()) {
            double done = wheelInches() * (sideways ? STRAFE_FACTOR : 1);
            if (sideways) {
                slid = done;
            } else {
                offWall = done;
            }
            double toGo = inches - done;
            if (toGo <= 0.25) {
                break;
            }
            if (done > furthest + 0.25) {
                furthest = done;
                stuck.reset();
            } else if (stuck.seconds() > 1.0) {
                stopWheels();
                doing = furthest < 0.1
                        ? "STOPPED: no movement counted (blocked, or encoder cables?). " + what
                        : String.format("STOPPED: blocked after %.1f in. %s", done, what);
                return false;
            }
            if (timer.seconds() > 2 + inches / 4) {
                stopWheels();
                doing = String.format("STOPPED: took too long, %.1f in. done. %s", done, what);
                return false;
            }
            // Eases in at the start (less slip) and off over the last SLOW_INCHES.
            double speed = Math.min(maxPower, Math.min(MIN_POWER + timer.seconds() * 1.5, toGo / SLOW_INCHES * maxPower));
            speed = Math.max(speed, MIN_POWER);
            setWheels(forward * speed + push, right * speed, headingFix());
            show();
        }
        stopWheels();
        return true;
    }

    /** Inches the wheels rolled since the move started: the average of the encoders that count. */
    double wheelInches() {
        double most = 0;
        for (int i = 0; i < 4; i++) {
            ticks[i] = Math.abs(wheels[i].getCurrentPosition() - startTicks[i]);
            most = Math.max(most, ticks[i]);
        }
        double sum = 0;
        int counting = 0;
        for (int i = 0; i < 4; i++) {
            if (ticks[i] >= 0.3 * most) {  // a wheel far behind the others has a dead encoder: left out
                sum += ticks[i];
                counting++;
            }
        }
        return counting == 0 ? 0 : sum / counting * INCH_PER_TICK;
    }

    /** Turn power that brings the heading back to 0 (0 if the IMU is off). Positive = turn clockwise. */
    double headingFix() {
        if (!imuOk) {
            return 0;
        }
        heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        if (Math.abs(heading) > 30) {  // that much off in a slide = the IMU is wrong, don't chase it
            imuOk = false;
            imuNote = String.format("said %.0f deg mid-drive: switched OFF, no heading hold", heading);
            heading = 0;
            return 0;
        }
        return Range.clip(HEADING_GAIN * heading, -MAX_HEADING_FIX, MAX_HEADING_FIX);  // turned left = turn right
    }

    void pause(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            show();
        }
    }

    /** TeleOp's mecanum formula: forward, right and turn (clockwise) are each -1 to 1. */
    void setWheels(double forward, double right, double turn) {
        double[] p = {forward + right + turn, forward - right - turn, forward - right + turn, forward + right - turn};
        double max = Math.max(1, Math.max(Math.max(Math.abs(p[0]), Math.abs(p[1])), Math.max(Math.abs(p[2]), Math.abs(p[3]))));
        for (int i = 0; i < 4; i++) {
            power[i] = p[i] / max;
            wheels[i].setPower(power[i]);
        }
    }

    void stopWheels() {
        setWheels(0, 0, 0);
    }

    // ================================================================ SETUP

    void setUp() {
        wheels = new DcMotor[] {hardwareMap.get(DcMotor.class, "topleft"), hardwareMap.get(DcMotor.class, "topright"),
                hardwareMap.get(DcMotor.class, "bottomleft"), hardwareMap.get(DcMotor.class, "bottomright")};
        wheels[0].setDirection(DcMotorSimple.Direction.REVERSE);  // same as TeleOp
        wheels[1].setDirection(DcMotorSimple.Direction.FORWARD);
        wheels[2].setDirection(DcMotorSimple.Direction.REVERSE);
        wheels[3].setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor wheel : wheels) {
            wheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);  // plain power; the encoders still count
            wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);  // all encoders read together, faster
        }
        imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu == null) {
            imuNote = "no 'imu' in the config: no heading hold (it still parks)";
        } else {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        }
    }

    /**
     * Every INIT loop: a robot standing flat must read pitch and roll near 0, else HUB_LOGO / HUB_USB are
     * wrong and the IMU is not used (it still parks, just without the heading hold).
     */
    void checkImu() {
        if (imu == null) {
            imuOk = false;
            return;
        }
        YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
        double pitch = a.getPitch(AngleUnit.DEGREES), roll = a.getRoll(AngleUnit.DEGREES);
        imuOk = Math.abs(pitch) < 20 && Math.abs(roll) < 20;
        imuNote = imuOk
                ? String.format("ok (pitch %.0f, roll %.0f, heading %.0f: turn it left by hand = goes up)", pitch, roll, a.getYaw(AngleUnit.DEGREES))
                : String.format("reads TILTED (pitch %.0f, roll %.0f): HUB_LOGO / HUB_USB wrong? OFF, no heading hold", pitch, roll);
    }

    // ================================================================ DRIVER HUB SCREEN

    void showInit() {
        telemetry.addLine("PARK: slides into the LOADING ZONE, then off the wall");
        telemetry.addLine("");
        telemetry.addLine("PLACE IT in the corner nearest our LOADING ZONE, touching both walls:");
        telemetry.addLine("  RED:  red wall + OPPOSITE WALL corner (zone is the next tile)");
        telemetry.addLine("  BLUE: blue wall + AUDIENCE WALL corner (zone is the next tile)");
        telemetry.addLine("");
        telemetry.addLine(intakeOnWall
                ? ">> INTAKE on our alliance wall, launcher facing the field <<"
                : ">> LAUNCHER on our alliance wall, intake facing the field <<");
        telemetry.addLine("   SQUARE switches which end is on the wall");
        telemetry.addLine("");
        telemetry.addLine(String.format("PLAN: wait %.0f s, slide %.0f in. to the DRIVERS' RIGHT (robot's %s),", WAIT_SECONDS,
                PARK_INCHES, intakeOnWall ? "left" : "right"));
        telemetry.addLine(String.format("      then %.0f in. out from the wall (LEAVE), stop.", OFF_WALL_INCHES));
        telemetry.addData("IMU", imuNote);
        telemetry.addData("Wheels", "FL %d  FR %d  BL %d  BR %d ticks", wheels[0].getCurrentPosition(),
                wheels[1].getCurrentPosition(), wheels[2].getCurrentPosition(), wheels[3].getCurrentPosition());
        telemetry.update();
    }

    void show() {
        telemetry.addData("Doing", doing);
        telemetry.addData("Slid", "%.1f of %.0f in. (drivers' right)", slid, PARK_INCHES);
        telemetry.addData("Off the wall", "%.1f of %.0f in.", offWall, OFF_WALL_INCHES);
        telemetry.addData("Heading", imuOk ? String.format("%+.1f deg (IMU)", heading) : "IMU off: " + imuNote);
        telemetry.addData("Wheels", "FL %d  FR %d  BL %d  BR %d ticks moved", ticks[0], ticks[1], ticks[2], ticks[3]);
        telemetry.addData("Power", "FL %+.2f  FR %+.2f  BL %+.2f  BR %+.2f", power[0], power[1], power[2], power[3]);
        telemetry.update();
    }
}
