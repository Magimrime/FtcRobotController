package org.firstinspires.ftc.teamcode;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamServer;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;

import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.Closeable;
import java.io.InputStream;
import java.io.OutputStream;
import java.lang.reflect.Field;
import java.net.HttpURLConnection;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.URL;
import java.util.HashSet;
import java.util.Set;
import java.util.concurrent.atomic.AtomicInteger;

/*
 * goBILDA mecanum StarterBot (BIOBUZZ). Left stick drives and strafes, right stick turns.
 * Either gamepad works.
 *
 * The two side feeder servos, the intake motor and the flywheel start spinning at START and run
 * for the whole match. The siphon only turns while R2 (the right trigger) is held, so balls go
 * into the flywheel when the driver asks, not all the time.
 *
 * Feeder direction: press L1 (left bumper) to make both feeders turn the other way, press it
 * again to go back. It stays that way until you press L1 again.
 *
 * Clearing jams, both spring back to normal as soon as you let go:
 *   hold L2 (left trigger)    intake motor and both feeders run backward
 *   hold R1 (right bumper)    siphon runs backward (wins over R2 if both are held)
 *
 * Flywheel speed: starts at 2800 RPM. The four buttons on the right side of the gamepad set it:
 *   top button (triangle / Y)     +100 RPM
 *   bottom button (cross / A)     -100 RPM
 * It stays between 2600 and 3500 and is always a round multiple of 100. The hub holds the speed
 * using the motor encoder, so it stays the same as the battery runs down.
 *
 * HEADING LOCK: press CIRCLE (either gamepad) and the robot turns itself so the launcher (the back,
 * where the camera is) points at the middle of a HIVE CELL: the one whose AprilTags are closest to
 * where it already points, so point roughly at the CELL you want first. The left stick still drives
 * and strafes. The gamepad buzzes once when it is on target. If the tags go out of view it keeps
 * the heading it had (IMU). Press CIRCLE again, or turn with the right stick, to let go. The
 * "Heading lock" line on the screen says what it is doing. Once on target it only turns again when
 * it is more than LOCK_RESTART degrees off, so it doesn't twitch.
 *
 * To test one wheel at a time, use the "Robot Hardware Test" utility on the Driver Station.
 *
 * Camera (the Limelight on the back). There are two ways to see what it sees:
 *   1. On the Driver Hub, BEFORE pressing START: press INIT, open the menu (three dots, top
 *      right) and choose Camera Stream. Tap the picture to get a new one. The Driver Station only
 *      allows this before START, and the gamepads are off while the picture is open: choose
 *      Camera Stream again to close it, then press START.
 *   2. Live, WHILE DRIVING: join a laptop or phone to the robot's Wi-Fi (the network the Driver
 *      Hub is on) and open  http://192.168.43.1:5800  in a browser. This is meant for practice:
 *      check the event rules before putting a laptop on the robot's Wi-Fi at a competition.
 * The "Camera" line on the screen says whether the picture is coming. With no camera, or with
 * the camera unplugged, everything else works exactly as before (the heading lock then only holds
 * the heading). After START the camera is switched to its AprilTag slot for the heading lock, so the
 * live view shows the gray AprilTag picture with the tags boxed.
 *
 * Robot Configuration names:
 *   topleft, topright, bottomleft, bottomright   wheel motors, Control Hub motor ports 0-3
 *   leftfeeder                                   intake servo, Control Hub servo 0
 *   mainmotorintake                              intake motor, Expansion Hub motor 0
 *   flywheel  (older configurations: turret)     flywheel motor, either name works
 *   rightfeeder                                  intake servo, Expansion Hub servo 0
 *   servosiphon                                  siphon servo, Expansion Hub servo 1
 *   limelight                                    camera, Control Hub USB 3.0 port (optional)
 *   imu                                          the Control Hub's own IMU (optional, heading lock)
 */
// The annotation is written out in full because this class is itself called TeleOp.
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp", group = "Robot")
public class TeleOp extends LinearOpMode {

    // Wheel directions, from the wheel test on 2026-10-05: with everything FORWARD only the front
    // right wheel rolled forward, so the other three are reversed here. Redo the test after any
    // rewiring: a wheel that rolls backward under its button needs the opposite setting.
    private static final DcMotorSimple.Direction TOP_LEFT = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction TOP_RIGHT = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction BOTTOM_LEFT = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction BOTTOM_RIGHT = DcMotorSimple.Direction.REVERSE;

    // Feeder directions. 2026-12-05: once the feeder servos were set to continuous mode, both
    // turned the wrong way, so both were flipped (left was FORWARD, right was REVERSE).
    // L1 flips them both while driving, see below.
    private static final DcMotorSimple.Direction LEFT_FEEDER = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction RIGHT_FEEDER = DcMotorSimple.Direction.FORWARD;

    // How hard things spin, 0 to 1.
    private static final double INTAKE_POWER = 1.0;
    private static final double SIPHON_POWER = 1.0;
    private static final double SIPHON_TRIGGER = 0.1;  // right trigger past this = siphon on
    private static final double REVERSE_TRIGGER = 0.1; // left trigger past this = intake backward

    // Flywheel speed, in RPM. Top / bottom face button moves it one step; it never leaves MIN..MAX
    // and is always rounded to a whole step.
    private static final double FLYWHEEL_START_RPM = 2800.0;
    private static final double FLYWHEEL_MIN_RPM = 2600.0;
    private static final double FLYWHEEL_MAX_RPM = 3500.0;
    private static final double FLYWHEEL_STEP_RPM = 100.0;

    // The flywheel motor, same numbers as RPMTest: goBILDA 1:1 Yellow Jacket, 28 encoder ticks
    // per turn, about 6000 RPM free speed. The PIDF lets the hub hold a speed on its own.
    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    private static final double FLYWHEEL_FREE_RPM = 6000.0;
    private static final double FLYWHEEL_P = 40.0;
    private static final double FLYWHEEL_I = 0.0;
    private static final double FLYWHEEL_D = 0.0;
    private static final double FLYWHEEL_F = 32767.0 / (FLYWHEEL_FREE_RPM * FLYWHEEL_TICKS_PER_REV / 60.0);

    // Camera. See "Camera" in the comment at the top for how to look at the picture.
    private static final String CAMERA_NAME = "limelight";  // its name in the Robot Configuration, as in Auto3 and Auto4
    private static final int CAMERA_PIPELINE = 0;           // Limelight pipeline with the plain color picture (Auto4 sets it up); 1 is the gray AprilTag one
    private static final int CAMERA_VIDEO_PORT = 5800;      // the Limelight sends its video from this port
    private static final boolean LIVE_VIEW = true;          // false = no live video for a laptop or phone
    private static final int LIVE_VIEW_PORT = 5800;         // the number after the colon in the browser address
    private static final String ROBOT_ADDRESS = "192.168.43.1";  // the Control Hub on its own Wi-Fi

    // ---------------- HEADING LOCK (CIRCLE). See "HEADING LOCK" at the top and HeadingLock below. ----------------
    private static final int PIPE_TAGS = 1;                 // Limelight slot that finds AprilTags (Auto3, Auto6 and the turret tests set it up)
    private static final double LOCK_TRIM = 0.0;            // degrees: + = shots go further RIGHT (seen from behind the launcher, looking where it shoots)
    private static final double LOCK_DEADBAND = 1.5;        // degrees: closer than this = on target, the robot stops turning
    private static final double LOCK_RESTART = 3.0;         // degrees: once on target it only turns again when MORE than this off (no twitching)
    private static final double LOCK_GAIN = 0.02;           // turn power per degree off (10 deg off = 0.2)
    private static final double LOCK_MIN_POWER = 0.08;      // enough to get the robot turning at all
    private static final double LOCK_MAX_POWER = 0.5;       // never turns faster than this while locked
    private static final double LOCK_MAX_POWER_NO_IMU = 0.3; // gentler with the camera alone: its pictures come late
    private static final double LOCK_LOST_SECONDS = 0.3;    // tags not in a picture for this long = out of view
    private static final double LOCK_GIVE_UP_SECONDS = 1.5; // still more than 45 deg off after this long: it lets go (see "Lock check")
    private static final double STICK_TAKES_OVER = 0.3;     // right stick pushed past this = the driver turns, the lock lets go
    // Which way the camera's degrees go. +1 for a Limelight mounted the right way up. If the robot
    // turns AWAY from the tags, the lock finds out by itself, uses -1 and says so on the "Lock check"
    // line: then write -1 here.
    private static final int CAMERA_SIGN = +1;
    // The Control Hub, as mounted on the robot (Jin's photo, 2026-12-09): standing upright on the robot's
    // left side, REV logo facing the robot's LEFT, USB ports pointing UP. A wrong pair here makes the IMU
    // measure turns about the wrong axis: the heading then hardly moves while the robot turns.
    private static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.LEFT;
    private static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB = RevHubOrientationOnRobot.UsbFacingDirection.UP;
    // HIVE tags 30-45, 4 per CELL in a row, this many inches along the row from the CELL's middle.
    private static final double[] TAG_PLACE = {-6.5, -2.75, 2.75, 6.5};
    private static final String[] CELLS = {"RED SCORING", "RED AUDIENCE", "BLUE AUDIENCE", "BLUE SCORING"};
    // The camera's slot is changed from two places (the picture before START, the lock after): one at a time.
    private static final Object PIPELINE_SWITCH = new Object();

    @Override
    public void runOpMode() {
        DcMotor topLeft = hardwareMap.get(DcMotor.class, "topleft");
        DcMotor topRight = hardwareMap.get(DcMotor.class, "topright");
        DcMotor bottomLeft = hardwareMap.get(DcMotor.class, "bottomleft");
        DcMotor bottomRight = hardwareMap.get(DcMotor.class, "bottomright");
        DcMotor intake = hardwareMap.get(DcMotor.class, "mainmotorintake");
        CRServo leftFeeder = hardwareMap.get(CRServo.class, "leftfeeder");
        CRServo rightFeeder = hardwareMap.get(CRServo.class, "rightfeeder");
        // The flywheel is "flywheel" in biobuzz.xml and "turret" in the older configuration: either
        // works (same as Auto5). Before, only "turret" worked, so with biobuzz.xml TeleOp stopped at
        // INIT and nothing spun, feeders included.
        DcMotorEx flywheel = hardwareMap.tryGet(DcMotorEx.class, "flywheel");
        if (flywheel == null) {
            flywheel = hardwareMap.get(DcMotorEx.class, "turret");
        }
        CRServo siphon = hardwareMap.get(CRServo.class, "servosiphon");

        topLeft.setDirection(TOP_LEFT);
        topRight.setDirection(TOP_RIGHT);
        bottomLeft.setDirection(BOTTOM_LEFT);
        bottomRight.setDirection(BOTTOM_RIGHT);
        for (DcMotor wheel : new DcMotor[] {topLeft, topRight, bottomLeft, bottomRight}) {
            wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);  // stop quickly when released
        }
        leftFeeder.setDirection(LEFT_FEEDER);
        rightFeeder.setDirection(RIGHT_FEEDER);
        String feederPorts = "left: " + port(leftFeeder) + "   right: " + port(rightFeeder);
        siphon.setDirection(DcMotorSimple.Direction.REVERSE);       // goBILDA's windmill direction

        // Flywheel: let it coast when stopped, and let the hub hold the speed from the encoder.
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setVelocityPIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F);

        // Camera: starts fetching its picture in the background. Nothing here waits for the camera.
        CameraView camera = new CameraView(hardwareMap);
        // Heading lock (CIRCLE): the camera's AprilTags + the Control Hub IMU. Either may be missing.
        HeadingLock lock = new HeadingLock(hardwareMap);

        // Wait for START. The screen is redrawn the whole time so the Camera line stays true.
        while (opModeInInit()) {
            telemetry.addLine("Ready. Feeders, intake and flywheel start when the match starts.");
            telemetry.addLine("Hold R2 (right trigger) to run the siphon. Triangle / cross changes flywheel speed.");
            telemetry.addLine("L1 flips the feeders' direction. Jams: hold L2 to reverse the intake, hold R1 to reverse the siphon.");
            telemetry.addLine("CIRCLE: heading lock, the launcher turns onto the HIVE tags (CIRCLE again or the right stick lets go).");
            telemetry.addData("Feeders", "plugged in at  %s", feederPorts);
            telemetry.addData("Camera", camera.status());
            telemetry.addData("Lock check", lock.check());
            telemetry.update();
            // A CIRCLE pressed now must not switch the lock on at START.
            gamepad1.circleWasPressed();
            gamepad2.circleWasPressed();
            sleep(50);
        }
        camera.matchStarted();
        lock.matchStarted();

        // Everything that just spins for the whole match. The siphon is on R2, below.
        intake.setPower(INTAKE_POWER);
        leftFeeder.setPower(INTAKE_POWER);
        rightFeeder.setPower(INTAKE_POWER);
        boolean intakeReversed = false;
        boolean feedersFlipped = false;  // true after L1: both feeders turn the other way
        double flywheelRpm = FLYWHEEL_START_RPM;
        flywheel.setVelocity(flywheelRpm * FLYWHEEL_TICKS_PER_REV / 60.0);

        while (opModeIsActive()) {
            // Flywheel speed: top face button (triangle / Y) up one step, bottom (cross / A) down one
            // step, either gamepad. The single | is on purpose so both gamepads get their press
            // cleared. Rounded to a whole step and kept inside MIN..MAX, then sent to the hub only
            // when it actually changes.
            double wantedRpm = flywheelRpm;
            if (gamepad1.yWasPressed() | gamepad2.yWasPressed()) wantedRpm += FLYWHEEL_STEP_RPM;
            if (gamepad1.aWasPressed() | gamepad2.aWasPressed()) wantedRpm -= FLYWHEEL_STEP_RPM;
            wantedRpm = Math.round(wantedRpm / FLYWHEEL_STEP_RPM) * FLYWHEEL_STEP_RPM;
            wantedRpm = Math.max(FLYWHEEL_MIN_RPM, Math.min(FLYWHEEL_MAX_RPM, wantedRpm));
            if (wantedRpm != flywheelRpm) {
                flywheelRpm = wantedRpm;
                flywheel.setVelocity(flywheelRpm * FLYWHEEL_TICKS_PER_REV / 60.0);
            }
            double measuredRpm = flywheel.getVelocity() * 60.0 / FLYWHEEL_TICKS_PER_REV;

            // Siphon: forward while R2 is held, backward while R1 is held (R1 wins), otherwise off.
            // Either gamepad. Sent every loop, so letting go returns it to normal at once.
            boolean siphonOn = gamepad1.right_trigger > SIPHON_TRIGGER || gamepad2.right_trigger > SIPHON_TRIGGER;
            boolean siphonReversed = gamepad1.right_bumper || gamepad2.right_bumper;
            siphon.setPower(siphonReversed ? -SIPHON_POWER : siphonOn ? SIPHON_POWER : 0.0);

            // Feeder direction: each press of L1 (left bumper) on either gamepad flips both feeders.
            // The single | is on purpose so both gamepads get their press cleared.
            if (gamepad1.leftBumperWasPressed() | gamepad2.leftBumperWasPressed()) {
                feedersFlipped = !feedersFlipped;
            }

            // Intake and both feeders: backward while L2 is held on either gamepad, forward otherwise.
            // Sent every loop, like the siphon, so if a hub blinks out for a moment they start
            // again by themselves instead of staying off for the rest of the match.
            intakeReversed = gamepad1.left_trigger > REVERSE_TRIGGER || gamepad2.left_trigger > REVERSE_TRIGGER;
            double intakePower = intakeReversed ? -INTAKE_POWER : INTAKE_POWER;
            double feederPower = feedersFlipped ? -intakePower : intakePower;
            intake.setPower(intakePower);
            leftFeeder.setPower(feederPower);
            rightFeeder.setPower(feederPower);

            // Whichever gamepad is pushed further drives. Stick Y reads negative when pushed forward.
            double forward = -stick(gamepad1.left_stick_y, gamepad2.left_stick_y);
            double strafe = stick(gamepad1.left_stick_x, gamepad2.left_stick_x);
            double turn = stick(gamepad1.right_stick_x, gamepad2.right_stick_x);

            // Heading lock: CIRCLE on either gamepad switches it on or off (the single | clears both
            // presses). Turning with the right stick lets go of it: the driver always wins. While it
            // is on, it does the turning and the left stick still drives and strafes.
            if (gamepad1.circleWasPressed() | gamepad2.circleWasPressed()) {
                lock.toggle();
            }
            if (lock.isOn() && Math.abs(turn) > STICK_TAKES_OVER) {
                lock.letGo("right stick turned");
            }
            lock.update(Math.abs(forward) < 0.05 && Math.abs(strafe) < 0.05);
            if (lock.isOn()) {
                turn = lock.turnPower();
            }
            lock.turnSent(turn);
            if (lock.justOnTarget()) {
                gamepad1.rumble(200);  // one short buzz: aimed, you can shoot
                gamepad2.rumble(200);
            }

            // Mecanum: each wheel adds up what forward, strafe and turn ask of it (goBILDA / gm0).
            double fl = forward + strafe + turn;
            double fr = forward - strafe - turn;
            double bl = forward - strafe + turn;
            double br = forward + strafe - turn;

            // Keep every wheel within -1..1 without changing the ratios between them.
            double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br)));
            if (max > 1.0) {
                fl /= max;
                fr /= max;
                bl /= max;
                br /= max;
            }

            topLeft.setPower(fl);
            topRight.setPower(fr);
            bottomLeft.setPower(bl);
            bottomRight.setPower(br);

            telemetry.addData("Heading lock", lock.status());
            telemetry.addData("Sticks", "GP1 L(%+.2f,%+.2f) R(%+.2f)   GP2 L(%+.2f,%+.2f) R(%+.2f)",
                    gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x,
                    gamepad2.left_stick_x, -gamepad2.left_stick_y, gamepad2.right_stick_x);
            telemetry.addData("Wheels", "FL %.2f  FR %.2f  BL %.2f  BR %.2f", fl, fr, bl, br);
            telemetry.addData("Siphon", siphonReversed ? "BACKWARD (R1 held)" : siphonOn ? "ON (R2 held)" : "off  (hold R2, R1 reverses)");
            telemetry.addData("Intake", intakeReversed ? "BACKWARD (L2 held)" : "forward  (hold L2 to reverse)");
            telemetry.addData("Feeders", "%s   power %+.1f   (%s)",
                    feedersFlipped ? "FLIPPED (L1 again = normal)" : "normal  (L1 flips)", feederPower, feederPorts);
            telemetry.addData("Flywheel", "%.0f RPM wanted, %.0f now   [triangle up, cross down, %.0f-%.0f]",
                    flywheelRpm, measuredRpm, FLYWHEEL_MIN_RPM, FLYWHEEL_MAX_RPM);
            telemetry.addData("Camera", camera.status());
            telemetry.addData("Lock check", lock.check());
            telemetry.update();
        }
        camera.stop();
        lock.stop();
    }

    /** The hub and port a servo has in the Robot Configuration, such as "Control Hub servo 0". */
    private String port(CRServo servo) {
        Set<String> hubs = hardwareMap.getNamesOf(servo.getController());
        return (hubs.isEmpty() ? "hub" : hubs.iterator().next()) + " servo " + servo.getPortNumber();
    }

    /** One stick axis from both gamepads: whichever is pushed further wins. */
    private static double stick(float pad1, float pad2) {
        return Math.abs(pad1) >= Math.abs(pad2) ? pad1 : pad2;
    }

    /**
     * The camera's picture, for people to look at. It does nothing with the picture itself.
     *
     * Before START it keeps fetching the Limelight's video (a stream of JPEG pictures on port 5800,
     * read the same way as in Auto4) so the Driver Station's Camera Stream has a picture to show.
     * For the whole OpMode it also runs the live view for a laptop or phone, see Relay below.
     * Everything slow happens on background threads, so driving never waits for the camera.
     */
    private static class CameraView implements CameraStreamSource {
        private final Limelight3A limelight;      // null = not in the Robot Configuration
        private String videoUrl;                  // where the Limelight's video is
        private Relay relay;                      // the live view; null = switched off
        private volatile boolean reading;         // true before START: the picture is being fetched
        private volatile byte[] newest;           // the newest picture, as a JPEG
        private volatile long newestTime;         // when it came, in milliseconds

        CameraView(HardwareMap hardwareMap) {
            limelight = hardwareMap.tryGet(Limelight3A.class, CAMERA_NAME);
            if (limelight == null) return;
            String address = limelightAddress();
            videoUrl = "http://" + address + ":" + CAMERA_VIDEO_PORT;
            reading = true;
            CameraStreamServer.getInstance().setSource(this);  // the SDK takes it away again when the OpMode ends
            background("camera picture", this::read);
            if (LIVE_VIEW) {
                relay = new Relay(address, CAMERA_VIDEO_PORT, LIVE_VIEW_PORT);
                relay.start();
            }
        }

        /** Call at START. The Driver Station cannot show the picture any more, so stop fetching it. */
        void matchStarted() {
            reading = false;
        }

        /** Call when the OpMode ends. */
        void stop() {
            reading = false;
            if (relay != null) relay.stop();
        }

        /** What the "Camera" line on the Driver Station screen says. */
        String status() {
            if (limelight == null) return "no \"" + CAMERA_NAME + "\" in the Robot Configuration";
            String live = "";
            if (relay != null && relay.isRunning()) {
                live = "Live: http://" + ROBOT_ADDRESS + ":" + LIVE_VIEW_PORT + " on a laptop or phone on the robot's Wi-Fi, "
                        + relay.viewers() + " watching" + (relay.problem().isEmpty() ? "" : " (" + relay.problem() + ")");
            } else if (relay != null) {
                live = "Live view is off: " + relay.problem();
            }
            if (!reading) return live.isEmpty() ? "the picture is only on this screen before START" : live;
            boolean coming = System.currentTimeMillis() - newestTime < 2000;
            return (coming ? "picture OK. Menu (three dots) -> Camera Stream shows it, tap it for a new one. "
                    : "NO PICTURE yet. Is the Limelight plugged in? ") + live;
        }

        /** Runs in the background before START: keeps the newest picture of the Limelight's video. */
        private void read() {
            synchronized (PIPELINE_SWITCH) {  // not if START already came: the heading lock wants the AprilTag slot then
                try {
                    if (reading) limelight.pipelineSwitch(CAMERA_PIPELINE);
                } catch (Exception e) {
                    // The picture then comes from whichever pipeline the Limelight is on.
                }
            }
            while (reading) {
                HttpURLConnection connection = null;
                try {
                    connection = (HttpURLConnection) new URL(videoUrl).openConnection();
                    connection.setConnectTimeout(2000);
                    connection.setReadTimeout(2000);
                    InputStream in = new BufferedInputStream(connection.getInputStream());
                    ByteArrayOutputStream picture = new ByteArrayOutputStream();
                    boolean inPicture = false;
                    int previous = -1;
                    int b;
                    while (reading && (b = in.read()) != -1) {
                        if (!inPicture && previous == 0xFF && b == 0xD8) {  // a JPEG starts
                            inPicture = true;
                            picture.reset();
                            picture.write(0xFF);
                        }
                        if (inPicture) {
                            picture.write(b);
                            if (previous == 0xFF && b == 0xD9) {  // and ends
                                inPicture = false;
                                newest = picture.toByteArray();
                                newestTime = System.currentTimeMillis();
                            } else if (picture.size() > 4000000) {  // far too big to be one picture: start over
                                inPicture = false;
                            }
                        }
                        previous = b;
                    }
                } catch (Exception e) {
                    // Limelight not ready, or unplugged: try again below.
                } finally {
                    if (connection != null) connection.disconnect();
                }
                try {
                    if (reading) Thread.sleep(500);
                } catch (InterruptedException e) {
                    return;
                }
            }
        }

        /** The Driver Station asks for a picture (Camera Stream was opened or tapped). */
        @Override
        public void getFrameBitmap(Continuation<? extends Consumer<Bitmap>> continuation) {
            byte[] jpeg = newest;
            Bitmap picture = jpeg == null ? null : BitmapFactory.decodeByteArray(jpeg, 0, jpeg.length);
            if (picture == null) return;  // nothing to show yet: the Driver Station keeps what it has
            continuation.dispatch(consumer -> consumer.accept(picture));
        }

        /** The Limelight's network address: the SDK keeps it inside, else the usual one. Same as in Auto4. */
        private String limelightAddress() {
            try {
                Field field = Limelight3A.class.getDeclaredField("inetAddress");
                field.setAccessible(true);
                return ((InetAddress) field.get(limelight)).getHostAddress();
            } catch (Exception e) {
                return "172.29.0.1";
            }
        }
    }

    /**
     * The live view. The Limelight is plugged into the Control Hub, so a laptop or phone on the
     * robot's Wi-Fi cannot reach it directly. This listens on the Control Hub instead and passes
     * everything on, both ways: a browser that opens http://192.168.43.1:5800 gets the Limelight's
     * video. It costs nothing while nobody is watching.
     */
    private static class Relay {
        private static final int MAX_VIEWERS = 3;  // more would only slow the Control Hub down

        private final String cameraAddress;
        private final int cameraPort;
        private final int listenPort;
        private final Set<Closeable> open = new HashSet<>();  // everything to close when the OpMode ends
        private final AtomicInteger viewers = new AtomicInteger();
        private volatile boolean running;
        private volatile String problem = "";
        private ServerSocket server;

        Relay(String cameraAddress, int cameraPort, int listenPort) {
            this.cameraAddress = cameraAddress;
            this.cameraPort = cameraPort;
            this.listenPort = listenPort;
        }

        /** Starts listening. Comes back at once; the work is done on background threads. */
        synchronized void start() {
            if (running) return;
            try {
                server = new ServerSocket();
                server.setReuseAddress(true);
                server.bind(new InetSocketAddress(listenPort));
                running = true;
                problem = "";
            } catch (Exception e) {
                problem = "cannot open port " + listenPort + " (" + e.getMessage() + ")";
                close(server);
                return;
            }
            ServerSocket listening = server;
            background("camera live view", () -> {
                while (running) {
                    try {
                        serve(listening.accept());
                    } catch (Exception e) {
                        if (running) problem = "stopped listening (" + e.getMessage() + ")";
                        return;
                    }
                }
            });
        }

        /** Stops listening and hangs up on everybody who is watching. */
        void stop() {
            running = false;
            Closeable[] all;
            synchronized (this) {
                close(server);
                all = open.toArray(new Closeable[0]);
                open.clear();
            }
            for (Closeable c : all) close(c);
        }

        boolean isRunning() {
            return running;
        }

        int viewers() {
            return viewers.get();
        }

        String problem() {
            return problem;
        }

        /** One viewer: connect to the camera, then copy both ways until either side hangs up. */
        private void serve(Socket viewer) {
            if (viewers.get() >= MAX_VIEWERS || !remember(viewer)) {
                close(viewer);
                return;
            }
            viewers.incrementAndGet();
            background("camera viewer", () -> {
                Socket camera = new Socket();
                try {
                    if (!remember(camera)) return;
                    camera.connect(new InetSocketAddress(cameraAddress, cameraPort), 2000);
                    camera.setTcpNoDelay(true);
                    viewer.setTcpNoDelay(true);
                    problem = "";
                    background("camera viewer asks", () -> copy(viewer, camera));  // what the browser asks for
                    copy(camera, viewer);                                           // the pictures coming back
                } catch (Exception e) {
                    problem = "the camera did not answer (" + e.getMessage() + ")";
                } finally {
                    forget(camera);
                    forget(viewer);
                    viewers.decrementAndGet();
                }
            });
        }

        /** Copies everything from one to the other, then closes both. */
        private void copy(Socket from, Socket to) {
            byte[] buffer = new byte[16 * 1024];
            try {
                InputStream in = from.getInputStream();
                OutputStream out = to.getOutputStream();
                int n;
                while ((n = in.read(buffer)) > 0) {
                    out.write(buffer, 0, n);
                    out.flush();
                }
            } catch (Exception e) {
                // Normal: somebody closed the page, or the OpMode ended.
            } finally {
                close(from);
                close(to);
            }
        }

        private synchronized boolean remember(Closeable c) {
            if (!running) return false;
            open.add(c);
            return true;
        }

        private void forget(Closeable c) {
            synchronized (this) {
                open.remove(c);
            }
            close(c);
        }

        private static void close(Closeable c) {
            try {
                if (c != null) c.close();
            } catch (Exception e) {
                // nothing useful to do
            }
        }
    }

    /**
     * The heading lock (CIRCLE). It turns the robot so the launcher, on the back with the camera,
     * points at the middle of a HIVE CELL. It only does the turning: the left stick still drives.
     *
     * How it aims. Every new camera picture says how many degrees the CELL's middle is from the
     * middle of the picture. With the IMU, that becomes a heading to hold: the heading the robot had
     * when the picture was TAKEN (pictures arrive a little late) plus those degrees. The IMU, which
     * is far quicker than the camera, then steers onto that heading every loop. When the tags go out
     * of view it keeps holding the last good heading. Pressed with no tags in view, it holds the
     * heading the robot has until a CELL comes into view. Without an IMU it steers on the camera
     * alone, more gently, and stops turning when the tags are out of view.
     *
     * No twitching: pressed when already within LOCK_RESTART degrees, it doesn't move at all. Once it
     * gets within LOCK_DEADBAND it stops, and it only turns again when more than LOCK_RESTART off.
     *
     * Self-check. The wheels are the one thing known to turn the right way (the drivers use them
     * every day), so it watches what happens while the robot is turned, by the lock or by the right
     * stick. If the IMU says the robot turned the OTHER way, the IMU is set up wrong (HUB_LOGO /
     * HUB_USB): it stops using it. If the tags move across the picture the wrong way, the camera's
     * degrees run backward (CAMERA_SIGN): it uses the other sign. The "Lock check" line says so.
     *
     * Headings here are in degrees, + = turned left (counterclockwise, seen from above), as the IMU
     * gives them. Turn power is + = right, like the right stick. The camera looks backward, so turning
     * right moves the CELL left in its picture.
     */
    private static class HeadingLock {
        private final Limelight3A limelight;  // null = no "limelight" in the Robot Configuration
        private final IMU imu;                // null = no "imu": the camera steers alone
        private volatile boolean running;     // false once the OpMode ends

        private boolean on;
        private int cell = -1;                // the CELL it locked onto (0-3, see CELLS); -1 = none yet
        private double target = Double.NaN;  // heading to hold (IMU only)
        private double error = Double.NaN;   // degrees still to turn, + = left; NaN = nothing to turn to
        private double aimTx;                 // newest: degrees the CELL's middle is right of the picture's middle (LOCK_TRIM added)
        private int tags;                     // how many of the CELL's 4 tags were in that picture
        private long seenMs = -100000;        // when the locked CELL was last in a picture
        private boolean onTarget;
        private boolean buzzed;               // the "on target" buzz was given for this lock
        private boolean buzzNow;
        private long farSinceMs = -1;         // since when it has been more than 45 deg off
        private double power;                 // turn power to send, + = right (as the right stick)
        private String letGoWhy = "";         // why it let go the last time

        private double heading = Double.NaN;  // IMU heading now (NaN = no IMU, or the IMU is not used)
        // The last few IMU headings with their times, to know the heading when a picture was taken.
        private final long[] pastMs = new long[64];
        private final double[] pastHeading = new double[64];
        private int pastNext, pastCount;

        // The camera's pictures.
        private double pictureTime = -1;      // Limelight time stamp of the last picture used
        private int pictureSlot = -1;
        private String pictureType = "";
        private final double[] prevTagTx = new double[16];  // HIVE tags 30-45 in the last picture (NaN = not in it)
        private long prevTakenMs;

        // Self-check (see above). The turn power that went to the wheels, and since when it has kept its sign.
        private double sent;
        private long sentSinceMs = -1;        // -1 = not turning
        private long stillSinceMs = -1;       // since when the left stick has been still (-1 = it is driving)
        private double imuAgree, cameraAgree; // degrees seen turning the expected way (minus the other way)
        private int cameraChecks;
        private boolean imuWrong;
        private int cameraSign = CAMERA_SIGN;

        HeadingLock(HardwareMap hardwareMap) {
            limelight = hardwareMap.tryGet(Limelight3A.class, CAMERA_NAME);
            IMU found = hardwareMap.tryGet(IMU.class, "imu");
            if (found != null) {
                try {
                    found.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
                } catch (Exception e) {
                    found = null;
                }
            }
            imu = found;
            java.util.Arrays.fill(prevTagTx, Double.NaN);
        }

        /** Call at START: the camera starts sending its pictures, from its AprilTag slot. */
        void matchStarted() {
            if (limelight == null) return;
            running = true;
            limelight.setPollRateHz(100);
            limelight.start();
            // Changing the slot waits for the camera to answer, so it is done in the background.
            background("camera AprilTag slot", () -> {
                for (int i = 0; i < 5 && running; i++) {
                    synchronized (PIPELINE_SWITCH) {
                        try {
                            if (limelight.pipelineSwitch(PIPE_TAGS)) return;
                        } catch (Exception e) {
                            // try again
                        }
                    }
                    try {
                        Thread.sleep(1000);
                    } catch (InterruptedException e) {
                        return;
                    }
                }
            });
        }

        void stop() {
            running = false;
            if (limelight != null) limelight.stop();
        }

        boolean isOn() {
            return on;
        }

        void toggle() {
            if (on) {
                letGo("CIRCLE");
            } else {
                on = true;
                cell = -1;
                target = heading;  // until a CELL is seen: hold the heading it has now (NaN without IMU)
                onTarget = true;   // already within LOCK_RESTART: don't move at all
                buzzed = false;
                farSinceMs = -1;
                letGoWhy = "";
            }
        }

        void letGo(String why) {
            on = false;
            power = 0;
            letGoWhy = why;
        }

        /** Turn power for this loop, + = right, like the right stick. */
        double turnPower() {
            return on ? power : 0;
        }

        /** True once per lock, the first time it is on target with the CELL in view. */
        boolean justOnTarget() {
            boolean now = buzzNow;
            buzzNow = false;
            return now;
        }

        /** Call every loop with the turn power that went to the wheels (lock or right stick), for the self-check. */
        void turnSent(double turn) {
            long now = System.currentTimeMillis();
            if (Math.abs(turn) < 0.12) {
                sentSinceMs = -1;
            } else if (sentSinceMs < 0 || Math.signum(turn) != Math.signum(sent)) {
                sentSinceMs = now;
            }
            sent = turn;
        }

        /** Has the robot been told to turn one way since before this time (+ 150 ms for it to get going)? */
        private boolean turningSince(long ms) {
            return sentSinceMs >= 0 && sentSinceMs + 150 <= ms;
        }

        /** Call every loop. still = the left stick is not driving (the camera check needs that). */
        void update(boolean still) {
            long now = System.currentTimeMillis();
            if (!still) {
                stillSinceMs = -1;
            } else if (stillSinceMs < 0) {
                stillSinceMs = now;
            }
            readImu(now);
            readCamera(now);
            if (!on) return;

            boolean inView = cell >= 0 && now - seenMs < LOCK_LOST_SECONDS * 1000;
            double maxPower;
            if (!Double.isNaN(heading)) {
                if (Double.isNaN(target)) target = heading;
                error = wrap(target - heading);
                maxPower = LOCK_MAX_POWER;
            } else if (inView) {
                error = -cameraSign * aimTx;  // no IMU: straight from the camera
                maxPower = LOCK_MAX_POWER_NO_IMU;
            } else {
                error = Double.NaN;  // no IMU and no tags: nothing to turn to
                maxPower = 0;
            }
            if (Double.isNaN(error)) {
                power = 0;
                return;
            }

            // On target: stop. Only turn again when clearly off (LOCK_RESTART), so it doesn't twitch.
            double off = Math.abs(error);
            if (onTarget && off > LOCK_RESTART) onTarget = false;
            if (!onTarget && off < LOCK_DEADBAND) onTarget = true;
            double size = onTarget ? 0 : Math.max(LOCK_MIN_POWER, Math.min(maxPower, LOCK_GAIN * off));
            power = -Math.signum(error) * size;  // error + = needs a LEFT turn = right stick to the left

            if (onTarget && inView && !buzzed) {
                buzzed = true;
                buzzNow = true;
            }

            // Safety: far off and not coming round: let go, don't spin.
            if (off > 45) {
                if (farSinceMs < 0) {
                    farSinceMs = now;
                } else if (now - farSinceMs > LOCK_GIVE_UP_SECONDS * 1000) {
                    letGo("still more than 45 deg off after " + LOCK_GIVE_UP_SECONDS + " s");
                }
            } else {
                farSinceMs = -1;
            }
        }

        private void readImu(long now) {
            if (imu == null || imuWrong) return;
            double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            if (Double.isNaN(yaw)) return;
            // Self-check: turned right (power +), the heading must go DOWN.
            if (!Double.isNaN(heading) && turningSince(now)) {
                imuAgree = Math.min(20, imuAgree - Math.signum(sent) * wrap(yaw - heading));
                if (imuAgree < -10) {  // 10 degrees the wrong way: this IMU set-up can't be used
                    imuWrong = true;
                    heading = Double.NaN;
                    target = Double.NaN;
                    return;
                }
            }
            heading = yaw;
            pastMs[pastNext] = now;
            pastHeading[pastNext] = yaw;
            pastNext = (pastNext + 1) % pastMs.length;
            pastCount = Math.min(pastCount + 1, pastMs.length);
        }

        /** The IMU heading at a time in the recent past (the oldest one kept if it is older); NaN without IMU. */
        private double headingAt(long ms) {
            if (pastCount == 0 || Double.isNaN(heading)) return Double.NaN;
            int i = (pastNext - 1 + pastMs.length) % pastMs.length;
            for (int n = 1; n < pastCount && pastMs[i] > ms; n++) {
                i = (i - 1 + pastMs.length) % pastMs.length;
            }
            return pastHeading[i];
        }

        private void readCamera(long now) {
            if (limelight == null || !running) return;
            LLResult result = limelight.getLatestResult();  // never waits
            if (result == null || result.getTimestamp() == pictureTime) return;  // no new picture
            pictureTime = result.getTimestamp();
            pictureSlot = result.getPipelineIndex();
            pictureType = String.valueOf(result.getPipelineType());
            if (pictureSlot != PIPE_TAGS) return;
            // When the picture was taken: it reached the Control Hub after the camera's own delays.
            long takenMs = result.getControlHubTimeStamp() - Math.round(result.getCaptureLatency() + result.getTargetingLatency());
            checkCamera(now, result, takenMs);
            if (!result.isValid()) return;

            double[] middle = new double[4];
            int[] count = new int[4];
            cellMiddles(result, middle, count);
            int use = on ? cell : -1;
            if (use < 0) {  // none picked yet: the CELL closest to where the launcher points
                for (int c = 0; c < 4; c++) {
                    if (count[c] > 0 && (use < 0 || Math.abs(middle[c] + LOCK_TRIM) < Math.abs(middle[use] + LOCK_TRIM))) {
                        use = c;
                    }
                }
            }
            if (!on || use < 0 || count[use] == 0) return;  // the locked CELL isn't in this picture
            cell = use;
            tags = count[use];
            aimTx = middle[use] + LOCK_TRIM;
            seenMs = now;
            double takenHeading = headingAt(takenMs);
            if (!Double.isNaN(takenHeading)) {
                target = takenHeading - cameraSign * aimTx;
            }
        }

        /**
         * Self-check of CAMERA_SIGN: while the robot is turned with the left stick still, the tags
         * must move across the picture the opposite way to the turn (turning right moves them left).
         * Each tag seen in two pictures in a row counts. 8 degrees the wrong way: use the other sign.
         */
        private void checkCamera(long now, LLResult result, long takenMs) {
            double[] tagTx = new double[16];
            java.util.Arrays.fill(tagTx, Double.NaN);
            if (result.isValid()) {
                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    int id = tag.getFiducialId();
                    if (id >= 30 && id <= 45) tagTx[id - 30] = tag.getTargetXDegrees();
                }
            }
            boolean still = stillSinceMs >= 0 && stillSinceMs + 300 <= prevTakenMs;
            if (still && turningSince(prevTakenMs) && takenMs > prevTakenMs && takenMs - prevTakenMs < 250) {
                double moved = 0;
                int n = 0;
                for (int i = 0; i < 16; i++) {
                    if (!Double.isNaN(tagTx[i]) && !Double.isNaN(prevTagTx[i])) {
                        moved += tagTx[i] - prevTagTx[i];
                        n++;
                    }
                }
                if (n > 0) {
                    cameraAgree = Math.min(20, cameraAgree - cameraSign * Math.signum(sent) * moved / n);
                    cameraChecks++;
                    if (cameraChecks >= 4 && cameraAgree < -8) {
                        cameraSign = -cameraSign;
                        cameraAgree = 0;
                        cameraChecks = 0;
                        if (on && !Double.isNaN(target) && cell >= 0) {
                            target -= 2 * cameraSign * aimTx;  // the heading it was holding was mirrored: put it right
                        }
                    }
                }
            }
            System.arraycopy(tagTx, 0, prevTagTx, 0, 16);
            prevTakenMs = takenMs;
        }

        /** The "Heading lock" line on the screen. */
        String status() {
            if (!on) {
                return "off   (CIRCLE: launcher onto the HIVE tags)" + (letGoWhy.isEmpty() ? "" : "   let go: " + letGoWhy);
            }
            long now = System.currentTimeMillis();
            boolean inView = cell >= 0 && now - seenMs < LOCK_LOST_SECONDS * 1000;
            String off = Double.isNaN(error) ? "" : String.format("%.1f deg off, ", Math.abs(error));
            String doing = Double.isNaN(error) ? "not turning" : onTarget ? "ON TARGET" : "turning " + (error > 0 ? "left" : "right");
            String slot = limelight == null ? "   (no camera: only holds the heading)"
                    : pictureSlot < 0 ? "   (no pictures from the camera yet)"
                    : pictureSlot != PIPE_TAGS ? "   (camera on slot " + pictureSlot + ", switching to its AprilTag slot " + PIPE_TAGS + ")"
                    : !pictureType.isEmpty() && !pictureType.contains("fiducial")
                        ? "   (camera slot " + PIPE_TAGS + " is \"" + pictureType + "\", not AprilTags: run Auto6's INIT once)"
                    : "";
            if (inView) {
                return String.format("ON  %s CELL, %d of 4 tags, %s%s", CELLS[cell], tags, off, doing) + slot;
            }
            if (Double.isNaN(heading)) {
                return "ON  no tags in view: waiting (no IMU to hold a heading)" + slot;
            }
            String what = cell < 0 ? "no HIVE tags seen yet" : String.format("%s CELL out of view %.1f s", CELLS[cell], (now - seenMs) / 1000.0);
            return "ON  " + what + ": holding the heading (IMU), " + off + doing + slot;
        }

        /** The "Lock check" line: what the lock has to work with, and what the self-check found. */
        String check() {
            String imuPart = imu == null ? "NO \"imu\": the camera steers alone"
                    : imuWrong ? "IMU turned the WRONG WAY, not used (check HUB_LOGO / HUB_USB)"
                    : imuAgree > 5 ? "IMU ok" : "IMU found";
            String cameraPart = limelight == null ? "NO \"" + CAMERA_NAME + "\": it can only hold the heading"
                    : cameraSign != CAMERA_SIGN ? "camera degrees ran BACKWARD: using " + cameraSign
                        + ", write " + cameraSign + " for CAMERA_SIGN in TeleOp.java"
                    : cameraChecks >= 4 && cameraAgree > 0 ? "camera ok"
                    : "camera found (turn with tags in view and the left stick still to check it)";
            return imuPart + ".  " + cameraPart;
        }
    }

    /**
     * For each CELL (0-3): how many of its 4 tags are in the picture, and the degrees its middle is
     * right of the picture's middle. The middle comes from the line through the CELL's tags (their
     * degrees against their place along the row) followed back to place 0, so seeing only one end of
     * the row still gives the middle. With one tag it is that tag. Same as the turret tests.
     */
    private static void cellMiddles(LLResult result, double[] middle, int[] count) {
        double[] sumPlace = new double[4], sumTx = new double[4], sumPP = new double[4], sumPT = new double[4];
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id < 30 || id > 45) continue;  // not a HIVE tag
            int c = (id - 30) / 4;
            double place = TAG_PLACE[(id - 30) % 4];
            double tx = tag.getTargetXDegrees();
            count[c]++;
            sumPlace[c] += place;
            sumTx[c] += tx;
            sumPP[c] += place * place;
            sumPT[c] += place * tx;
        }
        for (int c = 0; c < 4; c++) {
            middle[c] = Double.NaN;
            if (count[c] == 0) continue;
            double meanPlace = sumPlace[c] / count[c], meanTx = sumTx[c] / count[c];
            double spread = sumPP[c] - count[c] * meanPlace * meanPlace;
            middle[c] = meanTx;
            if (spread > 1e-6) {  // 2 or more tags: follow the row back to its middle
                double slope = (sumPT[c] - count[c] * meanPlace * meanTx) / spread;
                middle[c] = meanTx - slope * meanPlace;
            }
        }
    }

    /** An angle in degrees, brought into -180..180. */
    private static double wrap(double degrees) {
        while (degrees > 180) degrees -= 360;
        while (degrees <= -180) degrees += 360;
        return degrees;
    }

    /** Runs something on its own thread, one that never keeps the app alive. */
    private static void background(String name, Runnable work) {
        Thread thread = new Thread(work, name);
        thread.setDaemon(true);
        thread.start();
    }
}
