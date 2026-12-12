package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/*
 * Pinpoint test. Drives exactly like TeleOp and shows, side by side, where two different systems
 * think the robot is, and how far apart they are:
 *   PINPOINT    the goBILDA Pinpoint odometry computer: two odometry pods (small free-rolling
 *               wheels that don't slip like mecanum rollers) and its own IMU.
 *   WHEELS+IMU  what Auto5 uses today: the four drive-wheel encoders plus the Control Hub IMU,
 *               with Auto5's STRAFE_FACTOR for the sideways slip.
 * The field map draws both. Every loop also goes into a log file on the Control Hub,
 * /sdcard/FIRST/data/pinpoint-test-N.csv, to look at on a laptop afterward.
 *
 * BEFORE THE FIRST RUN
 *   1. Robot Configuration: the Pinpoint is an I2C device of type "goBILDA Pinpoint Odometry
 *      Computer", named "pinpoint" (PINPOINT_NAME below), on the I2C port its cable goes into.
 *   2. Don't touch the robot when you press INIT: the Pinpoint calibrates its IMU then.
 *   3. In INIT push the robot by hand and watch the "Pods" line (4-bar pods: about 12,100 counts a tile):
 *        push it FORWARD (intake first): the X pod count must go UP, Y hardly moves
 *        push it to its LEFT:            the Y pod count must go UP, X hardly moves
 *      If the OTHER count moves, the two pod cables are in each other's ports: swap them at the
 *      Pinpoint (the X port takes the pod that rolls forward). Then, if one goes down instead,
 *      flip X_POD_DIRECTION or Y_POD_DIRECTION below.
 *      The "Pods" line shows the counts the way the Pinpoint uses them, after those two settings.
 *      (The Pinpoint's own raw counters ignore the settings: the log file keeps those raw counts.)
 *      The Pinpoint line must say READY. "POD NOT DETECTED": check that pod's cable.
 *   4. Measure X_POD_OFFSET_MM and Y_POD_OFFSET_MM below. Until then, turning on the spot makes
 *      the Pinpoint position move in a small circle although the robot stays put.
 *
 * INIT (either gamepad): Y / triangle = BLUE, B / circle = RED. Same start spot as Odometry Test:
 *   RED    tile C1: X 60, Y 8.5, front facing the audience wall (heading -90)
 *   BLUE   tile D6: X 84, Y 135.5, front facing the back wall (heading 90)
 * While driving: Y / triangle = "the robot is back on the start spot": both start over there.
 *
 * Positions are on the real field in inches, seen from the audience (the same as Odometry Test):
 *   X from the RED wall toward the BLUE wall, Y from the audience wall toward the back wall,
 *   heading in degrees: 0 = facing the BLUE wall, 90 = facing the back wall, counter-clockwise +.
 *
 * GOOD TESTS
 *   - Drive straight forward 48 in. (two tiles): both should say 48.
 *   - Strafe sideways 48 in.: the Pinpoint should say 48; the wheels usually say a bit less or more.
 *     The "Measured" line then shows the real STRAFE_FACTOR to put in Auto5.
 *   - Spin on the spot 5 times and stop facing the way you began: the Pinpoint X and Y should come
 *     back (if they wander, the pod offsets are wrong), and the three headings should agree.
 *   - Drive a lap round the field and back onto the start spot: how far off each one ends up.
 */
@TeleOp(name = "Pinpoint Test", group = "Test")
public class PinpointTest extends LinearOpMode {

    // ================================================================ THE PINPOINT

    private static final String PINPOINT_NAME = "pinpoint";  // its name in the Robot Configuration
    // Where the pods sit, measured from the middle of the robot (the spot whose position is shown), in mm.
    //   X_POD_OFFSET_MM: how far the FORWARD pod is to the side of the middle: to the robot's left +, right -.
    //   Y_POD_OFFSET_MM: how far the SIDEWAYS pod is in front of the middle: toward the intake +, the launcher -.
    // NOT MEASURED YET: 0 means "right under the middle of the robot".
    private static final double X_POD_OFFSET_MM = 0.0;
    private static final double Y_POD_OFFSET_MM = 0.0;
    // Which goBILDA pods: 4-bar or swingarm. The wrong kind makes every Pinpoint distance about 1.5
    // times too long or too short (48 in. reads about 72 or 32). 4-bar checked 2026-12-09: about 12,300
    // counts for a one-tile push (4-bar: 12,128; swingarm would be 8,085).
    private static final GoBildaPinpointDriver.GoBildaOdometryPods POD_KIND =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    // FORWARD or REVERSED: the X pod must count up when the robot moves forward, the Y pod when it moves left.
    // KEEP BOTH EQUAL to Auto6's.
    // 2026-12-09 Jin's hand pushes found the two pod cables in each other's ports; Jin swapped them back
    // (X port = the pod that rolls forward, Y port = the one that rolls sideways). Measured after the swap,
    // raw counts: the X pod's count RISES going forward (one tile = about 12,200), so X is FORWARD; the
    // Y pod's count FALLS going left (one tile = about 12,000), so Y is REVERSED.
    private static final GoBildaPinpointDriver.EncoderDirection X_POD_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
    private static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;

    // ================================================================ WHEELS + IMU (as Auto5 and Odometry Test)

    // Wheel directions, same as TeleOp and Auto5. A wheel that rolls forward must count UP.
    private static final DcMotorSimple.Direction TOP_LEFT = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction TOP_RIGHT = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction BOTTOM_LEFT = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction BOTTOM_RIGHT = DcMotorSimple.Direction.REVERSE;

    // goBILDA 19.2:1 motors (537.7 ticks a turn), 96 mm mecanum wheels. Track width (left wheel to
    // right wheel) and wheel base (front axle to back axle) only matter for the wheels-only heading.
    private static final double TICKS_PER_REV = 537.7;
    private static final double WHEEL_DIAMETER_MM = 96.0;
    private static final double TRACK_WIDTH_MM = 350.0;  // approximate, as in Odometry Test
    private static final double WHEEL_BASE_MM = 300.0;   // approximate, as in Odometry Test
    private static final double MM_PER_INCH = 25.4;
    private static final double INCH_PER_TICK = Math.PI * WHEEL_DIAMETER_MM / TICKS_PER_REV / MM_PER_INCH;
    private static final double TURN_INCHES = 2.0 * (TRACK_WIDTH_MM + WHEEL_BASE_MM) / MM_PER_INCH;
    // Auto5's guess for the sideways slip: the wheels count 1 / 0.9 of the real sideways distance.
    // This test measures the real number (the "Measured" line).
    private static final double STRAFE_FACTOR = 0.9;

    // How the Control Hub sits on the robot (Jin's photo, 2026-12-09): standing upright on the robot's left
    // side, REV logo facing the robot's LEFT, USB ports pointing UP. Keep equal to TeleOp's and Auto6's.
    private static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.LEFT;
    private static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    // ================================================================ THE FIELD AND THE MAP

    private static final double ROBOT_LENGTH_IN = 17.0;
    private static final double RED_START_X = 60.0;
    private static final double RED_START_Y = ROBOT_LENGTH_IN / 2.0;
    private static final double FIELD_IN = 144.0;
    // The map: the whole field, 24 columns of 6 in. and 12 rows of 12 in.
    private static final int MAP_COLS = 24;
    private static final int MAP_ROWS = 12;
    private static final double IN_PER_COL = 6.0;
    private static final double IN_PER_ROW = 12.0;
    // The "Measured" factors are shown once the wheels have counted this many inches that way.
    private static final double MEASURE_MIN_IN = 12.0;

    // ================================================================ STATE

    private DcMotor[] wheels;
    private IMU imu;                       // the Control Hub's, null if not configured
    private GoBildaPinpointDriver pinpoint;  // null if not configured

    private boolean blue = false;
    private double startX, startY, startHeading;  // inches, inches, radians

    // WHEELS+IMU: field inches and radians
    private double wheelX, wheelY, wheelHeading;
    private double hubHeading;   // the Control Hub IMU's heading (field), for the heading line
    private double encoderTurn;  // radians turned since the start, from the wheels alone
    private final int[] prevTicks = new int[4];
    private final int[] ticksNow = new int[4];
    // Each wheel: power sent x ticks counted, added up. Positive = its encoder counts the way the
    // wheel is driven; negative = it counts backward (the back right one), so its counts get flipped.
    private final double[] evidence = new double[4];
    private final double[] sign = {1, 1, 1, 1};
    private final double[] counted = new double[4];
    private final boolean[] dead = new boolean[4];
    private final double[] power = new double[4];  // sent to the wheels this loop
    private double[] lastPower = new double[4];    // sent last loop: what the counts read now were driven by
    private double cmdForward, cmdStrafe, cmdTurn;

    // PINPOINT: the last position read, field inches and radians
    private double pinX, pinY, pinHeading;
    private boolean pinJumped = false;  // the last read moved further than a loop allows (skipped in the measuring)

    // The comparison
    private double maxApart;
    private double fwdPin, fwdWheels, sidePin, sideWheels;  // inches each one counted, for the measured factors
    private boolean[][] path = new boolean[MAP_ROWS][MAP_COLS];  // map squares the Pinpoint says the robot was in

    // The log file
    private BufferedWriter log;
    private String logNote = "";
    private final ElapsedTime clock = new ElapsedTime();

    @Override
    public void runOpMode() {
        setUp();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);  // so the map and the table line up

        // ------------------------------------------------------------ INIT
        while (opModeInInit()) {
            if (gamepad1.y || gamepad2.y) blue = true;
            if (gamepad1.b || gamepad2.b) blue = false;
            if (pinpoint != null) {
                pinpoint.update();
            }
            telemetry.addLine("=====  ALLIANCE: " + (blue ? "BLUE" : "RED") + "  =====");
            telemetry.addLine("Y / triangle = BLUE.  B / circle = RED.");
            telemetry.addLine("Start spot: front against the wall behind your HIVE, middle tile ("
                    + (blue ? "BLUE D6" : "RED C1") + ").");
            telemetry.addLine("");
            telemetry.addLine(pinpointLine());
            if (pinpoint != null) {
                telemetry.addLine(podLine());
                telemetry.addLine("Push the robot FORWARD: X pod must go UP.");
                telemetry.addLine("Push it to its LEFT:    Y pod must go UP.");
                telemetry.addLine("The other pod hardly moves. If it is the one");
                telemetry.addLine("that moves, swap the two pod cables.");
            }
            telemetry.addLine("Control Hub IMU: " + (imu != null ? "found" : "NOT in the configuration, wheels-only heading"));
            telemetry.update();
        }

        // ------------------------------------------------------------ START
        startX = blue ? FIELD_IN - RED_START_X : RED_START_X;
        startY = blue ? FIELD_IN - RED_START_Y : RED_START_Y;
        startHeading = blue ? Math.PI / 2 : -Math.PI / 2;  // front facing the wall behind our HIVE
        startOver();
        openLog();
        ElapsedTime loopTimer = new ElapsedTime();
        try {
            while (opModeIsActive()) {
                drive();
                double[] byWheels = updateWheels();
                double[] byPinpoint = updatePinpoint();
                measure(byWheels, byPinpoint);
                if (gamepad1.yWasPressed() | gamepad2.yWasPressed()) {
                    startOver();
                    logRow("start over");
                }
                double apart = Math.hypot(wheelX - pinX, wheelY - pinY);
                if (!pinJumped) {  // a read from before a start over would count as a huge difference
                    maxApart = Math.max(maxApart, apart);
                    int[] cell = mapCell(pinX, pinY);
                    path[cell[0]][cell[1]] = true;
                }
                logRow("");
                show(apart, loopTimer.milliseconds());
                loopTimer.reset();
            }
        } finally {
            closeLog();
        }
    }

    // ================================================================ SETUP

    private void setUp() {
        wheels = new DcMotor[] {hardwareMap.get(DcMotor.class, "topleft"), hardwareMap.get(DcMotor.class, "topright"),
                hardwareMap.get(DcMotor.class, "bottomleft"), hardwareMap.get(DcMotor.class, "bottomright")};
        DcMotorSimple.Direction[] directions = {TOP_LEFT, TOP_RIGHT, BOTTOM_LEFT, BOTTOM_RIGHT};
        for (int i = 0; i < 4; i++) {
            wheels[i].setDirection(directions[i]);
            wheels[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            wheels[i].setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);  // counts start at 0
            wheels[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);     // drive feels like TeleOp
        }
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);  // all encoders read together, faster
        }

        // tryGet returns null instead of stopping the program if the configuration doesn't have it.
        imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu != null) {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        }

        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, PINPOINT_NAME);
        if (pinpoint != null) {
            pinpoint.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
            pinpoint.setEncoderResolution(POD_KIND);
            pinpoint.setEncoderDirections(X_POD_DIRECTION, Y_POD_DIRECTION);
            pinpoint.resetPosAndIMU();  // position to 0 and calibrate its IMU: the robot must stand still
        }
    }

    /** Both estimates back to the start spot, and the comparison starts over. */
    private void startOver() {
        wheelX = startX;
        wheelY = startY;
        wheelHeading = hubHeading = startHeading;
        encoderTurn = 0.0;
        for (int i = 0; i < 4; i++) {
            prevTicks[i] = ticksNow[i] = wheels[i].getCurrentPosition();
        }
        if (imu != null) {
            imu.resetYaw();
        }
        if (pinpoint != null) {
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, startX, startY, AngleUnit.RADIANS, startHeading));
        }
        pinX = startX;
        pinY = startY;
        pinHeading = startHeading;
        maxApart = 0.0;
        fwdPin = fwdWheels = sidePin = sideWheels = 0.0;
        path = new boolean[MAP_ROWS][MAP_COLS];
    }

    // ================================================================ DRIVING (as TeleOp)

    private void drive() {
        // Whichever gamepad is pushed further drives.
        cmdForward = -stick(gamepad1.left_stick_y, gamepad2.left_stick_y);
        cmdStrafe = stick(gamepad1.left_stick_x, gamepad2.left_stick_x);
        cmdTurn = stick(gamepad1.right_stick_x, gamepad2.right_stick_x);
        double[] p = {cmdForward + cmdStrafe + cmdTurn, cmdForward - cmdStrafe - cmdTurn,
                cmdForward - cmdStrafe + cmdTurn, cmdForward + cmdStrafe - cmdTurn};
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(p[0]), Math.abs(p[1])), Math.max(Math.abs(p[2]), Math.abs(p[3]))));
        for (int i = 0; i < 4; i++) {
            power[i] = p[i] / max;
            wheels[i].setPower(power[i]);
        }
    }

    // ================================================================ WHEELS + IMU

    /**
     * The existing estimate, the way Auto5 and Odometry Test work it out: how far each wheel rolled
     * since the last loop, mecanum math for the robot's own forward and sideways move, the heading
     * from the Control Hub IMU, then turned into a field move. Returns this loop's move
     * {forward, left} in inches, BEFORE STRAFE_FACTOR (that is what the measuring needs).
     */
    private double[] updateWheels() {
        double[] d = new double[4];
        for (int i = 0; i < 4; i++) {
            ticksNow[i] = wheels[i].getCurrentPosition();
            int moved = ticksNow[i] - prevTicks[i];
            prevTicks[i] = ticksNow[i];
            evidence[i] += lastPower[i] * moved;
            boolean known = Math.abs(evidence[i]) > 30;
            if (known) {
                sign[i] = Math.signum(evidence[i]);
            }
            // Until a wheel has been driven enough to know which way its encoder counts, assume it
            // turned the way it was driven, so a backward encoder can't fake a sideways slide.
            d[i] = (known || lastPower[i] == 0 ? moved * sign[i] : Math.abs(moved) * Math.signum(lastPower[i])) * INCH_PER_TICK;
            counted[i] += Math.abs(moved);
        }
        lastPower = power.clone();
        // An encoder that hardly counts while the others have rolled a couple of inches isn't
        // working: its wheel is worked out from the other three.
        double total = counted[0] + counted[1] + counted[2] + counted[3];
        for (int i = 0; i < 4; i++) {
            double others = (total - counted[i]) / 3;
            dead[i] = others > 100 && counted[i] < 0.1 * others;
        }
        if (dead[0]) d[0] = d[2] + d[3] - d[1];
        if (dead[1]) d[1] = d[2] + d[3] - d[0];
        if (dead[2]) d[2] = d[0] + d[1] - d[3];
        if (dead[3]) d[3] = d[0] + d[1] - d[2];

        double forward = (d[0] + d[1] + d[2] + d[3]) / 4.0;
        double left = (-d[0] + d[1] + d[2] - d[3]) / 4.0;
        encoderTurn += (-d[0] + d[1] - d[2] + d[3]) / TURN_INCHES;
        if (imu != null) {
            hubHeading = startHeading + imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        }
        double newHeading = imu != null ? hubHeading : startHeading + encoderTurn;

        // The heading halfway through the move, so turning while driving doesn't bend the path.
        double mid = wheelHeading + wrap(newHeading - wheelHeading) / 2.0;
        double side = left * STRAFE_FACTOR;
        wheelX += forward * Math.cos(mid) - side * Math.sin(mid);
        wheelY += forward * Math.sin(mid) + side * Math.cos(mid);
        wheelHeading = newHeading;
        return new double[] {forward, left};
    }

    // ================================================================ PINPOINT

    /**
     * Reads the Pinpoint: it works out the position itself, about 1500 times a second. Returns this
     * loop's move {forward, left} in inches, in the robot's own directions (for the measuring).
     */
    private double[] updatePinpoint() {
        if (pinpoint == null) {
            return new double[] {0.0, 0.0};
        }
        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();
        double x = pose.getX(DistanceUnit.INCH);
        double y = pose.getY(DistanceUnit.INCH);
        double h = pose.getHeading(AngleUnit.RADIANS);
        double dx = x - pinX;
        double dy = y - pinY;
        double mid = pinHeading + wrap(h - pinHeading) / 2.0;
        pinX = x;
        pinY = y;
        pinHeading = h;
        // More than 6 in. in one loop is not driving (a start over, or a bad read): don't measure it.
        pinJumped = Math.hypot(dx, dy) > 6.0;
        return new double[] {dx * Math.cos(mid) + dy * Math.sin(mid), -dx * Math.sin(mid) + dy * Math.cos(mid)};
    }

    /**
     * The measured factors: Pinpoint inches / wheel inches, separately for driving forward and for
     * driving sideways. Only loops where the robot is clearly going one way and not turning count.
     * Sideways, that number is the real STRAFE_FACTOR (Auto5 guesses 0.9).
     */
    private void measure(double[] byWheels, double[] byPinpoint) {
        if (pinpoint == null || pinJumped || Math.abs(cmdTurn) > 0.05) {
            return;
        }
        double forward = byWheels[0];
        double left = byWheels[1];
        if (Math.abs(left) > 3 * Math.abs(forward)) {          // mostly sideways
            sidePin += byPinpoint[1] * Math.signum(left);
            sideWheels += Math.abs(left);
        } else if (Math.abs(forward) > 3 * Math.abs(left)) {  // mostly forward or back
            fwdPin += byPinpoint[0] * Math.signum(forward);
            fwdWheels += Math.abs(forward);
        }
    }

    private String pinpointLine() {
        if (pinpoint == null) {
            return "Pinpoint: NOT in the Robot Configuration (an I2C device named \"" + PINPOINT_NAME + "\")";
        }
        return String.format(Locale.US, "Pinpoint: %s   %.0f readings/s", pinpoint.getDeviceStatus(), pinpoint.getFrequency());
    }

    private String podLine() {
        return String.format(Locale.US, "Pods: X %7d   Y %7d  (counts)",
                counted(pinpoint.getEncoderX(), X_POD_DIRECTION), counted(pinpoint.getEncoderY(), Y_POD_DIRECTION));
    }

    /** A pod's raw count turned the way the Pinpoint uses it: the raw counters ignore setEncoderDirections. */
    private static int counted(int raw, GoBildaPinpointDriver.EncoderDirection direction) {
        return direction == GoBildaPinpointDriver.EncoderDirection.REVERSED ? -raw : raw;
    }

    // ================================================================ THE SCREEN

    private void show(double apart, double loopMs) {
        telemetry.addLine(String.format(Locale.US, "PINPOINT TEST  %s   loop %.0f ms", blue ? "BLUE" : "RED", loopMs));
        telemetry.addLine(pinpointLine());
        if (pinpoint != null) {
            telemetry.addLine(podLine());
        }
        telemetry.addLine("");
        telemetry.addLine("               X       Y    heading");
        if (pinpoint != null) {
            telemetry.addLine(row("P PINPOINT  ", pinX, pinY, pinHeading));
        } else {
            telemetry.addLine("P PINPOINT       --      --      --");
        }
        telemetry.addLine(row("W WHEELS+IMU", wheelX, wheelY, wheelHeading));
        if (pinpoint != null) {
            telemetry.addLine(String.format(Locale.US, "  W - P      %+6.1f  %+6.1f  %+6.1f",
                    wheelX - pinX, wheelY - pinY, Math.toDegrees(wrap(wheelHeading - pinHeading))));
            telemetry.addLine(String.format(Locale.US, "  apart %.1f in.   most so far %.1f in.", apart, maxApart));
        }
        telemetry.addLine(String.format(Locale.US, "Heading: Pinpoint %s  Hub IMU %s  wheels %+.1f",
                pinpoint != null ? String.format(Locale.US, "%+.1f", Math.toDegrees(wrap(pinHeading))) : "--",
                imu != null ? String.format(Locale.US, "%+.1f", Math.toDegrees(wrap(hubHeading))) : "--",
                Math.toDegrees(wrap(startHeading + encoderTurn))));
        if (pinpoint != null) {
            telemetry.addLine("Measured (Pinpoint / wheels):");
            telemetry.addLine("  sideways " + factor(sidePin, sideWheels) + String.format(Locale.US, "  (Auto5 STRAFE_FACTOR %.2f)", STRAFE_FACTOR));
            telemetry.addLine("  forward  " + factor(fwdPin, fwdWheels) + "  (should be 1.00)");
        }
        showMap();
        String[] names = {"FL", "FR", "BL", "BR"};
        StringBuilder w = new StringBuilder("Wheels:");
        for (int i = 0; i < 4; i++) {
            String status = dead[i] ? " NOT COUNTING" : Math.abs(evidence[i]) <= 30 ? " ?" : sign[i] < 0 ? " backward" : " ok";
            w.append(' ').append(names[i]).append(status);
        }
        telemetry.addLine(w.toString());
        if (!logNote.isEmpty()) {
            telemetry.addLine(logNote);
        }
        telemetry.addLine("Triangle = robot back on the start spot: both start over");
        telemetry.update();
    }

    private static String row(String name, double x, double y, double heading) {
        return String.format(Locale.US, "%s %6.1f  %6.1f  %+6.1f", name, x, y, Math.toDegrees(wrap(heading)));
    }

    /** "0.87 over 36 in." once there is enough to measure, else how far is still needed. */
    private static String factor(double pinInches, double wheelInches) {
        if (wheelInches < MEASURE_MIN_IN) {
            return String.format(Locale.US, "--   (drive %.0f in. more)", MEASURE_MIN_IN - wheelInches);
        }
        return String.format(Locale.US, "%.2f over %.0f in.", pinInches / wheelInches, wheelInches);
    }

    /** The map square {row, column} for a field position in inches; off the field it stays on the edge. */
    private static int[] mapCell(double xIn, double yIn) {
        int row = MAP_ROWS - 1 - (int) Math.floor(yIn / IN_PER_ROW);  // back wall at the top
        int col = (int) Math.floor(xIn / IN_PER_COL);                 // RED wall on the left
        return new int[] {Range.clip(row, 0, MAP_ROWS - 1), Range.clip(col, 0, MAP_COLS - 1)};
    }

    /** The whole field: tiles, HIVE CELLS, LOADING ZONES, the Pinpoint's path, the start, and both robots. */
    private void showMap() {
        char[][] map = new char[MAP_ROWS][MAP_COLS];
        for (int r = 0; r < MAP_ROWS; r++) {
            for (int c = 0; c < MAP_COLS; c++) {
                map[r][c] = (r % 2 == 0 && c % 4 == 0) ? '+' : ' ';  // corner of each tile
            }
        }
        mark(map, 59, 62, 'r');   // red HIVE CELLS
        mark(map, 59, 82, 'r');
        mark(map, 85, 62, 'b');   // blue HIVE CELLS
        mark(map, 85, 82, 'b');
        mark(map, 3, 102, 'L');   // red LOADING ZONE
        mark(map, 3, 114, 'L');
        mark(map, 141, 30, 'L');  // blue LOADING ZONE
        mark(map, 141, 42, 'L');
        for (int r = 0; r < MAP_ROWS; r++) {
            for (int c = 0; c < MAP_COLS; c++) {
                if (path[r][c]) map[r][c] = '.';
            }
        }
        mark(map, startX, startY, 'S');
        int[] w = mapCell(wheelX, wheelY);
        map[w[0]][w[1]] = 'W';
        if (pinpoint != null) {
            int[] p = mapCell(pinX, pinY);
            map[p[0]][p[1]] = (p[0] == w[0] && p[1] == w[1]) ? '@' : 'P';
        }

        StringBuilder border = new StringBuilder("+");
        for (int c = 0; c < MAP_COLS; c++) {
            border.append('-');
        }
        border.append('+');
        telemetry.addLine(border.toString());
        for (char[] row : map) {
            telemetry.addLine("|" + new String(row) + "|");
        }
        telemetry.addLine(border.toString());
        telemetry.addLine("RED wall left, BLUE right, audience at the bottom");
        telemetry.addLine("P Pinpoint  W wheels+IMU  @ both  . path  S start");
    }

    private static void mark(char[][] map, double xIn, double yIn, char symbol) {
        int[] cell = mapCell(xIn, yIn);
        map[cell[0]][cell[1]] = symbol;
    }

    // ================================================================ THE LOG FILE

    /** /sdcard/FIRST/data/pinpoint-test-N.csv, the first N not used yet. */
    private void openLog() {
        try {
            File dir = AppUtil.ROBOT_DATA_DIR;
            dir.mkdirs();
            File file;
            int n = 1;
            do {
                file = new File(dir, "pinpoint-test-" + n + ".csv");
                n++;
            } while (file.exists());
            log = new BufferedWriter(new FileWriter(file));
            log.write("t,pin_x,pin_y,pin_h,wheel_x,wheel_y,wheel_h,hub_imu_h,enc_h,pod_x,pod_y,"
                    + "fl,fr,bl,br,cmd_forward,cmd_strafe,cmd_turn,pin_status,alliance,event\n");
            logNote = "Log: " + file.getName();
            clock.reset();
        } catch (IOException e) {
            log = null;
            logNote = "Log: can't write it (" + e.getMessage() + ")";
        }
    }

    private void logRow(String event) {
        if (log == null) {
            return;
        }
        try {
            log.write(String.format(Locale.US, "%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,%d,%d,%d,%.2f,%.2f,%.2f,%s,%s,%s\n",
                    clock.seconds(), pinX, pinY, Math.toDegrees(wrap(pinHeading)),
                    wheelX, wheelY, Math.toDegrees(wrap(wheelHeading)), Math.toDegrees(wrap(hubHeading)),
                    Math.toDegrees(wrap(startHeading + encoderTurn)),
                    pinpoint != null ? pinpoint.getEncoderX() : 0, pinpoint != null ? pinpoint.getEncoderY() : 0,
                    ticksNow[0], ticksNow[1], ticksNow[2], ticksNow[3], cmdForward, cmdStrafe, cmdTurn,
                    pinpoint != null ? pinpoint.getDeviceStatus() : "none", blue ? "blue" : "red", event));
        } catch (IOException e) {
            logNote = "Log: stopped (" + e.getMessage() + ")";
            log = null;
        }
    }

    private void closeLog() {
        if (log == null) {
            return;
        }
        try {
            log.close();
        } catch (IOException ignored) {
            // nothing more to do: the robot is stopping
        }
        log = null;
    }

    // ================================================================ SMALL HELPERS

    /** One stick axis from both gamepads: whichever is pushed further wins. */
    private static double stick(float pad1, float pad2) {
        return Math.abs(pad1) >= Math.abs(pad2) ? pad1 : pad2;
    }

    /** Brings an angle in radians into -180..180 degrees, so -170 and +190 compare as the same. */
    private static double wrap(double radians) {
        while (radians > Math.PI) radians -= 2.0 * Math.PI;
        while (radians < -Math.PI) radians += 2.0 * Math.PI;
        return radians;
    }
}
