package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/*
 * AUTO9 DIAGONAL: shoot from the corner, then park (Jin, 2026-12-12: "starting at a diagonal facing the
 * hive, it waits 10 seconds, shoots 4 balls, then turns 45 degrees toward the parking spot and moves
 * forward to park"). No camera. One file: it shares nothing with the other autos.
 *
 * WHERE TO PUT THE ROBOT (Jin's drawing of 2026-12-12):
 *   RED   in the corner of the red alliance wall and the wall OPPOSITE the audience (tile A6), right
 *         next to the red LOADING ZONE (tile A5, against the red wall).
 *   BLUE  the same corner turned half a turn: the blue alliance wall and the AUDIENCE wall (tile F1),
 *         right next to the blue LOADING ZONE (tile F2).
 *   The robot stands across the corner at 45 degrees: its front (intake) toward the corner, touching
 *   both walls, its back (launcher) pointing at our HIVE. From there a true 45 degree diagonal points at
 *   the CELL nearest that corner (red: the OPPOSITE-wall CELL, blue: the AUDIENCE-wall CELL).
 *   Turn the turret by hand so the launcher points straight back; Auto9 holds it there (brake).
 *
 * WHAT IT DOES
 *   1. At START the flywheel speeds up to RPM, and the robot waits WAIT_SECONDS (10).
 *   2. It shoots the 4 balls the way Auto1 does: intake and feeders on, the siphon turns 3 times
 *      forward, half a turn backward, 2 times forward again (SHOOT_TURNS, BACK_TURNS, AGAIN_TURNS:
 *      about 11 s). Then the flywheel, intake and feeders stop.
 *   3. It turns TURN_DEGREES (45) to its RIGHT on the spot (clockwise, seen from above). The launcher
 *      then points along our alliance wall at the LOADING ZONE, and the robot's sides are about 3.5 in.
 *      off both walls (so LEAVE already counts from here on).
 *   4. It drives DRIVE_INCHES (24) straight toward the LOADING ZONE, LAUNCHER END FIRST (the launcher
 *      is the end that points there), and stops. 24 in. puts the middle of the robot over the middle of
 *      the LOADING ZONE's tile. PARK (5 points) only needs the robot partly in the zone, touching no wall.
 *   About 24.5 s in all. The INIT screen shows the time line from the numbers below.
 *
 * WHAT TELLS IT HOW FAR IT TURNED AND DROVE
 *   heading   the Control Hub IMU ("imu"; the hub stands upright on the robot's left side: logo LEFT,
 *             USB UP, the same as Auto6 / Auto7). No IMU, or the hub looks tilted (HUB_LOGO / HUB_USB
 *             wrong): the Pinpoint's own heading. Neither: the wheel encoders.
 *   distance  the Pinpoint's two pods ("pinpoint"). No Pinpoint, or its pods don't count: the four
 *             drive-wheel encoders.
 *   The INIT screen says which ones it found. Check in INIT: turn the robot to its LEFT by hand and
 *   "Heading" must go UP.
 *
 * Hardware names: topleft, topright, bottomleft, bottomright, mainmotorintake, leftfeeder, rightfeeder,
 * servosiphon, the flywheel ("flywheel" in biobuzz.xml, "turret" in the older configuration: either
 * works), and if they are there: imu, pinpoint, turretspinner.
 */
@Autonomous(name = "Auto9 Diagonal Shoot Park", group = "Robot", preselectTeleOp = "TeleOp")
public class Auto9 extends LinearOpMode {

    // ================================================================ THE KNOBS (change these)

    static final double WAIT_SECONDS = 10.0;     // after START, before the first shot

    // SHOOTING (Auto1's numbers). The siphon can't count its turns: each turn lasts SECONDS_PER_TURN,
    // so time one siphon turn at SIPHON_POWER and put that number here.
    // RPM: from the corner the CELL is about 69 in. from the robot's middle. Auto6 / Auto7 shoot 2800 RPM
    // from about 54 in., and a ball's reach grows with the square of the speed, so 69 in. needs about
    // 2800 x sqrt(69 / 54) = 3200 (a GUESS: Auto1 uses 3000). Balls short: raise it; too long: lower it.
    static final double RPM = 3200.0;
    static final double SIPHON_POWER = 0.5;
    static final double SECONDS_PER_TURN = 2.0;
    static final double SHOOT_TURNS = 3.0;       // siphon turns forward
    static final double BACK_TURNS = 0.5;        // then backward
    static final double AGAIN_TURNS = 2.0;       // then forward again, so every ball is out

    // THE TURN after shooting, on the spot.
    // If the drive team aims at the OTHER CELL of our HIVE from this corner, the robot stands about 11 deg
    // steeper: then 34 lines it up with the wall again.
    static final double TURN_DEGREES = 45.0;
    static final boolean TURN_RIGHT = true;      // true = to its right (clockwise seen from above): red A6 / blue F1 corner

    // THE PARK DRIVE after the turn, straight.
    static final double DRIVE_INCHES = 24.0;     // one tile: the robot's middle ends over the middle of the LOADING ZONE tile
    static final boolean LAUNCHER_FIRST = true;  // true = back (launcher) end leading, false = front (intake) end leading
    static final double DRIVE_POWER = 0.5;       // top power on the way (it slows down over the last SLOW_INCHES)
    static final double TURN_POWER = 0.5;        // top power while turning

    // FEEDERS: the old auto directions, the same as Auto1 (Jin, 2026-12-05: the autos keep theirs).
    // TeleOp, Auto6 and Auto7 run them the other way (left REVERSE, right FORWARD): if the feeders push
    // the balls the wrong way in Auto9, swap these two.
    static final DcMotorSimple.Direction LEFT_FEEDER = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction RIGHT_FEEDER = DcMotorSimple.Direction.REVERSE;

    // ================================================================ FINER SETTINGS

    static final double TICKS_PER_REV = 28.0;              // flywheel motor encoder (as Auto1 and TeleOp)
    static final double TURN_CLOSE = 1.5;                  // degrees: this close to the goal = turned
    static final double TURN_GAIN = 0.01;                  // turning power per degree still to go
    static final double MIN_TURN_POWER = 0.2;              // the least power that still turns the robot
    static final double TURN_TIME_LIMIT = 3.0;             // seconds: a turn never takes longer than this
    static final double SLOW_INCHES = 8.0;                 // slows down over the last this many inches
    static final double MIN_DRIVE_POWER = 0.2;             // the least power that still moves the robot
    static final double HOLD_GAIN = 0.02, MAX_HOLD = 0.3;  // keeps the heading while it drives straight
    static final double DRIVE_TIME_LIMIT = 4.0;            // seconds: stops even if not there (a wall, another robot)
    static final double INCH_PER_TICK = Math.PI * 96 / 25.4 / 537.7;  // drive wheels: 96 mm, 537.7 ticks a turn
    static final double TURN_RADIUS = (350 + 300) / 2.0 / 25.4;      // inches from the middle to the wheels (Auto6's)
    static final double TURN_ESTIMATE = 1.5, DRIVE_ESTIMATE = 2.0;    // seconds, only for the time line on the INIT screen

    // HOW THE CONTROL HUB IS MOUNTED (Jin's photo of 2026-12-09, the same as Auto6 / Auto7): upright on the
    // robot's left side, the REV logo facing the robot's left, the USB ports pointing up.
    static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.LEFT;
    static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB = RevHubOrientationOnRobot.UsbFacingDirection.UP;
    static final double HUB_TILT_MAX = 30;  // degrees: the hub looks tilted more than this = HUB_LOGO / HUB_USB are wrong: IMU not used
    static final double HUB_STUCK = 15;     // degrees: the backup says it turned this far while the hub IMU says under 3 = the IMU stopped

    // THE PINPOINT. Keep these EQUAL to the same names in Auto6.java and PinpointTest.java (measured 2026-12-09).
    static final String PINPOINT_NAME = "pinpoint";
    static final double X_POD_OFFSET_MM = 79.0;   // forward pod: 3.1 in. LEFT of the middle
    static final double Y_POD_OFFSET_MM = -176.0; // sideways pod: 6.9 in. BEHIND the middle
    static final GoBildaPinpointDriver.GoBildaOdometryPods POD_KIND = GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    static final GoBildaPinpointDriver.EncoderDirection X_POD_DIRECTION = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIRECTION = GoBildaPinpointDriver.EncoderDirection.REVERSED;
    static final double POD_CHECK = 8, POD_DEAD = 0.25;  // after POD_CHECK in. on the wheels, pods under POD_DEAD of that = not counting
    static final int POD_BAD_READS = 10;                 // this many bad Pinpoint readings in a row while driving = use the wheels

    // ================================================================ THE ROBOT

    DcMotor[] wheels;  // topleft, topright, bottomleft, bottomright
    DcMotorEx flywheel;
    DcMotor intake;
    CRServo leftFeeder, rightFeeder, siphon;
    IMU imu;                        // null = not in the configuration, or not used
    GoBildaPinpointDriver pinpoint; // null = not in the configuration
    String flywheelName = "flywheel", turretNote, imuNote = "", pinNote = "";

    // What it measures with. Heading: "hub IMU", "Pinpoint" or "wheels". Distance: "Pinpoint pods" or "wheels".
    String headingFrom = "wheels", distanceFrom = "wheels";
    boolean hubTilted = false;
    double hubPitch, hubRoll;

    // The Pinpoint's last good reading (inches, degrees in its own numbers), and its heading at START.
    boolean pinReady = false;
    int pinBadReads = 0;
    double pinX, pinY, pinH, pinStartH;
    int[] startTicks = new int[4];

    ElapsedTime match = new ElapsedTime();
    String step = "INIT";
    double turnedDeg = Double.NaN, drovePods = Double.NaN, droveWheels = Double.NaN, doneAt = Double.NaN;

    @Override
    public void runOpMode() {
        setUp();
        while (!isStarted() && !isStopRequested()) {
            readPinpoint();
            showInit();
        }
        waitForStart();
        if (isStopRequested()) {
            return;
        }
        match.reset();
        startHeading();
        flywheel.setVelocity(RPM * TICKS_PER_REV / 60.0);  // speeds up during the wait

        // 1. WAIT
        step = "waiting";
        while (opModeIsActive() && match.seconds() < WAIT_SECONDS) {
            readPinpoint();
            show(String.format("%.1f s until shooting", WAIT_SECONDS - match.seconds()));
        }

        // 2. SHOOT: the intake and feeders push the balls up to the siphon the whole time.
        step = "shooting";
        setIntake(1.0);
        spinSiphon(SHOOT_TURNS);
        spinSiphon(-BACK_TURNS);
        spinSiphon(AGAIN_TURNS);
        setIntake(0);
        flywheel.setVelocity(0);

        // 3. TURN toward the LOADING ZONE.
        step = "turning";
        turn();

        // 4. DRIVE into the LOADING ZONE.
        step = "parking";
        drive();
        doneAt = match.seconds();

        step = "done";
        while (opModeIsActive()) {
            show("parked");
        }
    }

    // ================================================================ SHOOTING

    /** Turns the siphon that many times: positive = forward (shooting), negative = backward. */
    void spinSiphon(double turns) {
        siphon.setPower(Math.signum(turns) * SIPHON_POWER);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < Math.abs(turns) * SECONDS_PER_TURN) {
            readPinpoint();
            show(String.format("siphon %s, about %.1f of %.1f turns", turns > 0 ? "forward" : "backward",
                    timer.seconds() / SECONDS_PER_TURN, Math.abs(turns)));
        }
        siphon.setPower(0);
    }

    void setIntake(double power) {
        intake.setPower(power);
        leftFeeder.setPower(power);
        rightFeeder.setPower(power);
    }

    double rpm() {
        return flywheel.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    // ================================================================ TURNING AND DRIVING

    /**
     * Turns on the spot to TURN_DEGREES right (or left) of the way the drive team put the robot down.
     * With the hub IMU or the Pinpoint it turns until the heading is within TURN_CLOSE of that, and
     * turns back a little if it went too far. With only the wheels it turns until they have rolled the
     * distance that turn takes, and stops.
     */
    void turn() {
        double goal = TURN_RIGHT ? -TURN_DEGREES : TURN_DEGREES;  // in heading numbers: + = left
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime settled = new ElapsedTime();
        double backupStart = backupHeading();
        while (opModeIsActive() && timer.seconds() < TURN_TIME_LIMIT) {
            readPinpoint();
            double turnPower;
            if (headingFrom.equals("wheels")) {
                double rolled = wheelTurnDegrees();
                if (rolled >= Math.abs(goal) - TURN_CLOSE) {
                    break;
                }
                double left = Math.abs(goal) - rolled;
                turnPower = Math.max(MIN_TURN_POWER, Math.min(TURN_POWER, TURN_GAIN * left)) * (goal < 0 ? 1 : -1);
            } else {
                if (headingFrom.equals("Pinpoint") && pinBadReads >= POD_BAD_READS) {
                    pinNote = "the Pinpoint stopped answering while turning: wheels from here on";
                    headingFrom = "wheels";
                    distanceFrom = "wheels";
                    continue;
                }
                double heading = heading();
                // The hub IMU stopped answering? (It reads the same while the Pinpoint or the wheels turn.)
                if (headingFrom.equals("hub IMU") && Math.abs(heading) < 3
                        && Math.abs(wrap(backupHeading() - backupStart)) > HUB_STUCK) {
                    imuNote = "the hub IMU stopped turning with the robot: " + backupName() + " from here on";
                    headingFrom = backupName();
                    continue;
                }
                double error = wrap(heading - goal);  // + = too far left: turn right
                if (Math.abs(error) <= TURN_CLOSE) {
                    if (settled.seconds() > 0.2) {
                        break;
                    }
                    turnPower = 0;
                } else {
                    settled.reset();
                    turnPower = Range.clip(TURN_GAIN * error, -TURN_POWER, TURN_POWER);
                    if (Math.abs(turnPower) < MIN_TURN_POWER) {
                        turnPower = Math.copySign(MIN_TURN_POWER, turnPower);
                    }
                }
            }
            setWheels(0, turnPower);
            show(String.format("turning %.0f deg %s", TURN_DEGREES, TURN_RIGHT ? "right" : "left"));
        }
        setWheels(0, 0);
        turnedDeg = headingFrom.equals("wheels") ? wheelTurnDegrees() : Math.abs(heading());
    }

    /**
     * Drives straight DRIVE_INCHES, launcher end first (LAUNCHER_FIRST), keeping the heading the turn
     * ended at. The distance comes from the Pinpoint's pods (how far its position moved, whichever way
     * it thinks it points), or from the four wheels if it has no Pinpoint or the pods don't count.
     */
    void drive() {
        double holdHeading = TURN_RIGHT ? -TURN_DEGREES : TURN_DEGREES;
        double podStartX = pinX, podStartY = pinY;
        int[] ticks0 = new int[4];
        for (int i = 0; i < 4; i++) {
            ticks0[i] = wheels[i].getCurrentPosition();
        }
        pinBadReads = 0;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < DRIVE_TIME_LIMIT) {
            readPinpoint();
            droveWheels = wheelInches(ticks0);
            drovePods = pinpoint != null ? Math.hypot(pinX - podStartX, pinY - podStartY) : Double.NaN;
            if (distanceFrom.equals("Pinpoint pods")) {
                if (pinBadReads >= POD_BAD_READS) {
                    distanceFrom = "wheels";
                    pinNote = "the Pinpoint stopped answering while driving: wheels from here on";
                } else if (droveWheels > POD_CHECK && drovePods < POD_DEAD * droveWheels) {
                    distanceFrom = "wheels";
                    pinNote = String.format("the pods counted %.1f in. while the wheels drove %.1f: wheels from here on", drovePods, droveWheels);
                }
            }
            double done = distanceFrom.equals("Pinpoint pods") ? drovePods : droveWheels;
            double left = DRIVE_INCHES - done;
            if (left <= 0) {
                break;
            }
            double power = Math.max(MIN_DRIVE_POWER, DRIVE_POWER * Math.min(1, left / SLOW_INCHES));
            double hold = 0;
            if (!headingFrom.equals("wheels")) {
                hold = Range.clip(HOLD_GAIN * wrap(heading() - holdHeading), -MAX_HOLD, MAX_HOLD);
            }
            setWheels(LAUNCHER_FIRST ? -power : power, hold);
            show(String.format("driving into the LOADING ZONE: %.1f of %.0f in. (%s)", done, DRIVE_INCHES, distanceFrom));
        }
        setWheels(0, 0);
    }

    /** forward: + = front (intake) first. turn: + = to the right (clockwise seen from above). */
    void setWheels(double forward, double turn) {
        double[] p = {forward + turn, forward - turn, forward + turn, forward - turn};
        double max = Math.max(1, Math.max(Math.abs(p[0]), Math.abs(p[1])));
        for (int i = 0; i < 4; i++) {
            wheels[i].setPower(p[i] / max);
        }
    }

    // ================================================================ WHERE IT POINTS, HOW FAR IT WENT

    /** Zeroes the heading at START: 0 = the way the drive team put the robot down. */
    void startHeading() {
        for (int i = 0; i < 4; i++) {
            startTicks[i] = wheels[i].getCurrentPosition();
        }
        readPinpoint();
        pinStartH = pinH;
        if (imu != null && !hubTilted) {
            imu.resetYaw();
            headingFrom = "hub IMU";
        } else if (pinpoint != null && pinReady) {
            headingFrom = "Pinpoint";
        } else {
            headingFrom = "wheels";
        }
        distanceFrom = pinpoint != null && pinReady ? "Pinpoint pods" : "wheels";
    }

    /** Degrees turned since START, + = to the left (counter-clockwise seen from above). */
    double heading() {
        if (headingFrom.equals("hub IMU")) {
            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
            return angles.getYaw(AngleUnit.DEGREES);
        }
        if (headingFrom.equals("Pinpoint")) {
            return wrap(pinH - pinStartH);
        }
        return Double.NaN;  // the wheels can only say how far, see wheelTurnDegrees()
    }

    /** What takes over if the hub IMU stops: the Pinpoint if it answers, else the wheels. */
    String backupName() {
        return pinpoint != null && pinReady ? "Pinpoint" : "wheels";
    }

    double backupHeading() {
        return backupName().equals("Pinpoint") ? wrap(pinH - pinStartH) : wheelTurnDegrees();
    }

    /** How far the robot has turned since START by the wheels: how far they rolled, either way. */
    double wheelTurnDegrees() {
        return Math.toDegrees(wheelInches(startTicks) / TURN_RADIUS);
    }

    /** Inches the wheels rolled since those counts (the 4 wheels together, whichever way each turned). */
    double wheelInches(int[] from) {
        double sum = 0;
        for (int i = 0; i < 4; i++) {
            sum += Math.abs(wheels[i].getCurrentPosition() - from[i]);
        }
        return sum / 4 * INCH_PER_TICK;
    }

    /** Reads the Pinpoint. Only a good (READY) reading changes pinX, pinY, pinH. */
    void readPinpoint() {
        if (pinpoint == null) {
            return;
        }
        pinpoint.update();
        boolean good = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        double x = pinpoint.getPosX(DistanceUnit.INCH), y = pinpoint.getPosY(DistanceUnit.INCH);
        double h = pinpoint.getHeading(AngleUnit.DEGREES);
        if (good && !Double.isNaN(x) && !Double.isNaN(y) && !Double.isNaN(h)) {
            pinX = x;
            pinY = y;
            pinH = h;
            pinReady = true;
            pinBadReads = 0;
        } else {
            pinBadReads++;
        }
    }

    static double wrap(double degrees) {
        while (degrees > 180) degrees -= 360;
        while (degrees < -180) degrees += 360;
        return degrees;
    }

    // ================================================================ SETUP

    void setUp() {
        wheels = new DcMotor[] {hardwareMap.get(DcMotor.class, "topleft"), hardwareMap.get(DcMotor.class, "topright"),
                hardwareMap.get(DcMotor.class, "bottomleft"), hardwareMap.get(DcMotor.class, "bottomright")};
        wheels[0].setDirection(DcMotorSimple.Direction.REVERSE);  // same as TeleOp and Auto6
        wheels[2].setDirection(DcMotorSimple.Direction.REVERSE);
        wheels[3].setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor wheel : wheels) {
            wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        flywheel = hardwareMap.tryGet(DcMotorEx.class, "flywheel");
        if (flywheel == null) {
            flywheelName = "turret";
            flywheel = hardwareMap.get(DcMotorEx.class, "turret");
        }
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setVelocityPIDFCoefficients(40.0, 0.0, 0.0, 32767.0 / (6000.0 * TICKS_PER_REV / 60.0));

        intake = hardwareMap.get(DcMotor.class, "mainmotorintake");
        leftFeeder = hardwareMap.get(CRServo.class, "leftfeeder");
        rightFeeder = hardwareMap.get(CRServo.class, "rightfeeder");
        leftFeeder.setDirection(LEFT_FEEDER);
        rightFeeder.setDirection(RIGHT_FEEDER);
        siphon = hardwareMap.get(CRServo.class, "servosiphon");
        siphon.setDirection(DcMotorSimple.Direction.REVERSE);

        // The turret is never turned: brake on, power 0, so the launcher stays pointing straight back.
        DcMotor turret = hardwareMap.tryGet(DcMotor.class, "turretspinner");
        if (turret != null) {
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            turret.setPower(0);
            turretNote = "held still (brake): point the launcher straight back by hand";
        } else {
            turretNote = "no \"turretspinner\" in the configuration: nothing to hold";
        }

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu != null) {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        } else {
            imuNote = "no \"imu\" in the configuration";
        }

        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, PINPOINT_NAME);
        if (pinpoint != null) {
            pinpoint.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
            pinpoint.setEncoderResolution(POD_KIND);
            pinpoint.setEncoderDirections(X_POD_DIRECTION, Y_POD_DIRECTION);
            pinpoint.resetPosAndIMU();  // calibrates its IMU: don't touch the robot for a moment after INIT
        } else {
            pinNote = "no \"" + PINPOINT_NAME + "\" in the configuration: the wheels measure the distance";
        }
    }

    // ================================================================ THE DRIVER HUB SCREEN

    void showInit() {
        double shootSeconds = (SHOOT_TURNS + BACK_TURNS + AGAIN_TURNS) * SECONDS_PER_TURN;
        double total = WAIT_SECONDS + shootSeconds + TURN_ESTIMATE + DRIVE_ESTIMATE;
        telemetry.addLine(String.format("AUTO9: wait %.0f s, shoot 4, turn %.0f deg %s, drive %.0f in. %s into the LOADING ZONE",
                WAIT_SECONDS, TURN_DEGREES, TURN_RIGHT ? "right" : "left", DRIVE_INCHES,
                LAUNCHER_FIRST ? "launcher first" : "intake first"));
        telemetry.addLine("Put it across the corner at 45 deg, intake into the corner, launcher at our HIVE:");
        telemetry.addLine("  RED: red wall + OPPOSITE wall corner (A6).  BLUE: blue wall + AUDIENCE wall corner (F1).");
        telemetry.addLine(String.format("Time line: wait %.1f + shoot %.1f + turn ~%.1f + drive ~%.1f = about %.1f s of 30%s",
                WAIT_SECONDS, shootSeconds, TURN_ESTIMATE, DRIVE_ESTIMATE, total, total > 29 ? "  TOO LONG: park may be cut off" : ""));
        telemetry.addData("Flywheel", "\"%s\", %.0f RPM", flywheelName, RPM);

        if (imu != null) {
            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
            hubPitch = angles.getPitch(AngleUnit.DEGREES);
            hubRoll = angles.getRoll(AngleUnit.DEGREES);
            hubTilted = !(Math.abs(hubPitch) <= HUB_TILT_MAX && Math.abs(hubRoll) <= HUB_TILT_MAX);
            if (hubTilted) {
                telemetry.addData("Heading", "hub IMU NOT USED: it looks tilted (pitch %.0f, roll %.0f): HUB_LOGO / HUB_USB wrong?"
                        + " Using the %s", hubPitch, hubRoll, pinpoint != null ? "Pinpoint" : "wheels");
            } else {
                telemetry.addData("Heading", "hub IMU %.1f deg (turn the robot LEFT by hand: it must go UP)",
                        angles.getYaw(AngleUnit.DEGREES));
            }
        } else {
            telemetry.addData("Heading", "%s: using the %s", imuNote, pinpoint != null ? "Pinpoint" : "wheels");
        }
        if (pinpoint != null) {
            telemetry.addData("Pinpoint", "%s   pods %.1f, %.1f in.   own heading %.1f deg",
                    pinpoint.getDeviceStatus(), pinX, pinY, pinH);
        } else {
            telemetry.addData("Pinpoint", pinNote);
        }
        telemetry.addData("Feeders", "left %s, right %s (the old auto directions)", LEFT_FEEDER, RIGHT_FEEDER);
        telemetry.addData("Turret", turretNote);
        telemetry.update();
    }

    void show(String what) {
        telemetry.addData("Auto9", "%s  %.1f s", step.toUpperCase(), match.seconds());
        telemetry.addLine(what);
        if (step.equals("waiting") || step.equals("shooting")) {
            telemetry.addData("Flywheel", "%.0f of %.0f RPM", rpm(), RPM);
        } else {
            telemetry.addData("Flywheel", "off (%.0f RPM, slowing down)", rpm());
        }
        double heading = heading();
        if (Double.isNaN(heading)) {
            telemetry.addData("Heading", "none: the turn is measured by how far the wheels roll");
        } else {
            telemetry.addData("Heading", "%.1f deg (%s)", heading, headingFrom);
        }
        String drove = "";
        if (!Double.isNaN(droveWheels)) {
            drove = String.format("   (%swheels %.1f in.)",
                    Double.isNaN(drovePods) ? "" : String.format("pods %.1f in., ", drovePods), droveWheels);
        }
        telemetry.addData("Distance", "by the %s%s", distanceFrom, drove);
        if (!Double.isNaN(turnedDeg)) {
            telemetry.addData("Turned", "%.1f deg (goal %.0f)", turnedDeg, TURN_DEGREES);
        }
        if (!Double.isNaN(doneAt)) {
            telemetry.addData("Parked", "at %.1f s", doneAt);
        }
        if (!imuNote.isEmpty()) {
            telemetry.addData("IMU", imuNote);
        }
        if (!pinNote.isEmpty()) {
            telemetry.addData("Pinpoint", pinNote);
        }
        telemetry.update();
    }
}
