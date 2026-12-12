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
 * Park: the simplest AUTO. It replaced Auto2.
 * Jin, 2026-12-12: "all it does is move forward 10 inches (the auto is called park)", then: "by pressing
 * buttons it can go forward further by 5 inch intervals. Also, another 2 buttons can add or subtract
 * wait time in 2 second intervals. This wait time is directly at the beginning".
 *
 * WHAT IT DOES after START: first waits the picked wait time (right at the beginning, 0 = goes at once),
 * then drives the picked distance straight forward (the intake end leads) and stops. Nothing else: no
 * camera, no shooting, only the four drive wheels move.
 *
 * PICKING IN INIT (gamepad 1 or 2), shown big on the Driver Hub:
 *   D-pad UP / DOWN       forward distance + / - 5 in. (starts at 10 in.)
 *   D-pad RIGHT / LEFT    wait time + / - 2 s (starts at 0 s)
 *
 * PLACING IT: put it where it should start, with the intake pointing the way it should drive.
 *
 * MOVING: the distance comes from the wheel encoders (the average of the wheels that count, so a wheel
 * that counts backward or a dead encoder doesn't matter). The hub IMU holds it straight if it is mounted
 * the way HUB_LOGO / HUB_USB say; if not, it drives without that and still goes forward.
 */
@Autonomous(name = "Park", group = "Robot", preselectTeleOp = "TeleOp")
public class Park extends LinearOpMode {

    // ================================================================ KNOBS (change these)

    // Where the INIT picks start, how much one press changes them, and their limits.
    static final double START_INCHES = 10, STEP_INCHES = 5, MAX_INCHES = 120;  // forward distance
    static final double START_WAIT = 0, STEP_WAIT = 2, MAX_WAIT = 26;          // seconds, AUTO is 30 s
    static final double DRIVE_POWER = 0.3;    // gentle: accuracy over speed
    static final double ROUGH_SPEED = 12;     // inches a second at DRIVE_POWER (a guess), only for the INIT warning

    static final double MIN_POWER = 0.12, SLOW_INCHES = 4;            // eases off over the last few inches
    static final double HEADING_GAIN = 0.02, MAX_HEADING_FIX = 0.2;   // turn power per degree off, and its cap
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
    String doing = "INIT";
    double driven;         // inches done so far, for the screen
    double forwardInches = START_INCHES;  // picked in INIT with D-pad UP / DOWN
    double waitSeconds = START_WAIT;      // picked in INIT with D-pad RIGHT / LEFT
    boolean upWas, downWas, rightWas, leftWas;  // buttons last loop: one press = one step

    @Override
    public void runOpMode() {
        setUp();
        while (opModeInInit()) {
            readPicks();
            checkImu();
            telemetry.addLine("PARK: waits, then drives forward (intake first) and stops");
            telemetry.addLine("");
            telemetry.addLine(String.format(">> WAIT %s s, then FORWARD %s in. <<", fmt(waitSeconds), fmt(forwardInches)));
            telemetry.addLine("");
            telemetry.addLine("D-pad UP / DOWN:     forward +" + fmt(STEP_INCHES) + " / -" + fmt(STEP_INCHES) + " in.");
            telemetry.addLine("D-pad RIGHT / LEFT:  wait +" + fmt(STEP_WAIT) + " / -" + fmt(STEP_WAIT) + " s");
            telemetry.addLine("Place it with the intake pointing the way it should go.");
            if (waitSeconds + 1 + forwardInches / ROUGH_SPEED > 29) {
                telemetry.addLine("WARNING: wait + drive may not fit in the 30 s AUTO: it stops where it is at 30 s");
            }
            telemetry.addData("IMU", imuNote);
            telemetry.addData("Wheels", "FL %d  FR %d  BL %d  BR %d ticks", wheels[0].getCurrentPosition(),
                    wheels[1].getCurrentPosition(), wheels[2].getCurrentPosition(), wheels[3].getCurrentPosition());
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }

        if (imuOk) {
            imu.resetYaw();  // heading 0 = the way it was placed
        }
        ElapsedTime clock = new ElapsedTime();
        while (opModeIsActive() && clock.seconds() < waitSeconds) {
            doing = String.format("waiting %.0f of %s s", clock.seconds(), fmt(waitSeconds));
            show();
        }

        if (forwardInches <= 0) {
            doing = "done: forward distance is 0, so it stays put";
        } else if (driveForward(forwardInches)) {
            doing = String.format("PARKED: drove %.1f in.", driven);
        }
        while (opModeIsActive()) {  // keeps the screen up until AUTO ends
            show();
        }
    }

    /** INIT buttons: each press (not holding) moves a pick one step, within its limits. */
    void readPicks() {
        boolean up = gamepad1.dpad_up || gamepad2.dpad_up, down = gamepad1.dpad_down || gamepad2.dpad_down;
        boolean right = gamepad1.dpad_right || gamepad2.dpad_right, left = gamepad1.dpad_left || gamepad2.dpad_left;
        if (up && !upWas) {
            forwardInches = Math.min(MAX_INCHES, forwardInches + STEP_INCHES);
        }
        if (down && !downWas) {
            forwardInches = Math.max(0, forwardInches - STEP_INCHES);
        }
        if (right && !rightWas) {
            waitSeconds = Math.min(MAX_WAIT, waitSeconds + STEP_WAIT);
        }
        if (left && !leftWas) {
            waitSeconds = Math.max(0, waitSeconds - STEP_WAIT);
        }
        upWas = up;
        downWas = down;
        rightWas = right;
        leftWas = left;
    }

    // ================================================================ DRIVING

    /**
     * Drives `inches` straight forward, holding heading 0. Stops early (false) if it is blocked for a
     * second (or the encoders don't count), or if it takes far too long.
     */
    boolean driveForward(double inches) {
        doing = "driving forward";
        for (int i = 0; i < 4; i++) {
            startTicks[i] = wheels[i].getCurrentPosition();
        }
        ElapsedTime timer = new ElapsedTime(), stuck = new ElapsedTime();
        double furthest = 0;
        boolean ok = true;
        while (opModeIsActive()) {
            driven = wheelInches();
            double toGo = inches - driven;
            if (toGo <= 0.25) {
                break;
            }
            if (driven > furthest + 0.25) {
                furthest = driven;
                stuck.reset();
            } else if (stuck.seconds() > 1.0) {
                doing = furthest < 0.1
                        ? "STOPPED: no movement counted (blocked, or encoder cables?)"
                        : String.format("STOPPED: blocked after %.1f in.", driven);
                ok = false;
                break;
            }
            if (timer.seconds() > 2 + inches / 4) {
                doing = String.format("STOPPED: took too long, %.1f in. done", driven);
                ok = false;
                break;
            }
            // Eases in at the start (less slip) and off over the last SLOW_INCHES.
            double speed = Math.min(DRIVE_POWER, Math.min(MIN_POWER + timer.seconds() * 1.5, toGo / SLOW_INCHES * DRIVE_POWER));
            setWheels(Math.max(speed, MIN_POWER), 0, headingFix());
            show();
        }
        setWheels(0, 0, 0);
        return ok;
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
        if (Math.abs(heading) > 30) {  // that much off on a short drive = the IMU is wrong, don't chase it
            imuOk = false;
            imuNote = String.format("said %.0f deg mid-drive: switched OFF, no heading hold", heading);
            heading = 0;
            return 0;
        }
        return Range.clip(HEADING_GAIN * heading, -MAX_HEADING_FIX, MAX_HEADING_FIX);  // turned left = turn right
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
            imuNote = "no 'imu' in the config: no heading hold (it still drives)";
        } else {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        }
    }

    /**
     * Every INIT loop: a robot standing flat must read pitch and roll near 0, else HUB_LOGO / HUB_USB are
     * wrong and the IMU is not used (it still drives, just without the heading hold).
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

    static String fmt(double inches) {
        return inches == Math.rint(inches) ? String.valueOf((int) inches) : String.valueOf(inches);
    }

    void show() {
        telemetry.addData("Doing", doing);
        telemetry.addData("Picked", "wait %s s, forward %s in.", fmt(waitSeconds), fmt(forwardInches));
        telemetry.addData("Driven", "%.1f of %s in. forward", driven, fmt(forwardInches));
        telemetry.addData("Heading", imuOk ? String.format("%+.1f deg (IMU)", heading) : "IMU off: " + imuNote);
        telemetry.addData("Wheels", "FL %d  FR %d  BL %d  BR %d ticks moved", ticks[0], ticks[1], ticks[2], ticks[3]);
        telemetry.addData("Power", "FL %+.2f  FR %+.2f  BL %+.2f  BR %+.2f", power[0], power[1], power[2], power[3]);
        telemetry.update();
    }
}
