package org.firstinspires.ftc.teamcode;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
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
 *
 * Two gamepads:
 *   GAMEPAD 1 (the driver) does everything written below: driving, siphon, feeders, intake and
 *     the flywheel speed.
 *   GAMEPAD 2 (the shooter helper) can ONLY control the flywheel: square turns it off and on,
 *     triangle +100 RPM, cross -100 RPM. Its sticks, triggers, bumpers and other buttons do
 *     nothing, so the robot never moves from gamepad 2.
 *   The flywheel starts spinning at START, so with nobody on gamepad 2 it works as before.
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
 * Flywheel speed: starts at 2800 RPM. The four buttons on the right side of the gamepad set it,
 * on gamepad 1 or gamepad 2:
 *   top button (triangle / Y)     +100 RPM
 *   bottom button (cross / A)     -100 RPM
 * It stays between 2600 and 3500 and is always a round multiple of 100. The hub holds the speed
 * using the motor encoder, so it stays the same as the battery runs down.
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
 * the camera unplugged, everything else works exactly as before.
 *
 * Robot Configuration names:
 *   topleft, topright, bottomleft, bottomright   wheel motors, Control Hub motor ports 0-3
 *   leftfeeder                                   intake servo, Control Hub servo 0
 *   mainmotorintake                              intake motor, Expansion Hub motor 0
 *   flywheel  (older configurations: turret)     flywheel motor, either name works
 *   rightfeeder                                  intake servo, Expansion Hub servo 0
 *   servosiphon                                  siphon servo, Expansion Hub servo 1
 *   limelight                                    camera, Control Hub USB 3.0 port (optional)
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

        // Wait for START. The screen is redrawn the whole time so the Camera line stays true.
        while (opModeInInit()) {
            telemetry.addLine("Ready. Feeders, intake and flywheel start when the match starts.");
            telemetry.addLine("Hold R2 (right trigger) to run the siphon. Triangle / cross changes flywheel speed.");
            telemetry.addLine("L1 flips the feeders' direction. Jams: hold L2 to reverse the intake, hold R1 to reverse the siphon.");
            telemetry.addLine("Gamepad 2: flywheel ONLY (square on/off, triangle up, cross down). It cannot drive.");
            telemetry.addData("Feeders", "plugged in at  %s", feederPorts);
            telemetry.addData("Camera", camera.status());
            telemetry.update();
            sleep(50);
        }
        camera.matchStarted();

        // Everything that just spins for the whole match. The siphon is on R2, below.
        intake.setPower(INTAKE_POWER);
        leftFeeder.setPower(INTAKE_POWER);
        rightFeeder.setPower(INTAKE_POWER);
        boolean intakeReversed = false;
        boolean feedersFlipped = false;  // true after L1: both feeders turn the other way
        double flywheelRpm = FLYWHEEL_START_RPM;
        boolean flywheelOn = true;  // gamepad 2's square turns it off and on
        flywheel.setVelocity(flywheelRpm * FLYWHEEL_TICKS_PER_REV / 60.0);

        while (opModeIsActive()) {
            // Flywheel speed: top face button (triangle / Y) up one step, bottom (cross / A) down one
            // step, either gamepad. This is the ONLY thing gamepad 2 can do. The single | is on
            // purpose so both gamepads get their press cleared. Rounded to a whole step and kept
            // inside MIN..MAX, then sent to the hub only when it actually changes.
            double wantedRpm = flywheelRpm;
            if (gamepad1.yWasPressed() | gamepad2.yWasPressed()) wantedRpm += FLYWHEEL_STEP_RPM;
            if (gamepad1.aWasPressed() | gamepad2.aWasPressed()) wantedRpm -= FLYWHEEL_STEP_RPM;
            wantedRpm = Math.round(wantedRpm / FLYWHEEL_STEP_RPM) * FLYWHEEL_STEP_RPM;
            wantedRpm = Math.max(FLYWHEEL_MIN_RPM, Math.min(FLYWHEEL_MAX_RPM, wantedRpm));
            // Square on gamepad 2 turns the flywheel off, and on again at the speed it had.
            // The speed can still be changed while it is off; it is used when it comes back on.
            boolean onOffPressed = gamepad2.squareWasPressed();
            if (onOffPressed) flywheelOn = !flywheelOn;
            if (wantedRpm != flywheelRpm || onOffPressed) {
                flywheelRpm = wantedRpm;
                flywheel.setVelocity(flywheelOn ? flywheelRpm * FLYWHEEL_TICKS_PER_REV / 60.0 : 0.0);
            }
            double measuredRpm = flywheel.getVelocity() * 60.0 / FLYWHEEL_TICKS_PER_REV;

            // Everything below is gamepad 1 only. Gamepad 2 is read nowhere else in the loop.

            // Siphon: forward while R2 is held, backward while R1 is held (R1 wins), otherwise off.
            // Sent every loop, so letting go returns it to normal at once.
            boolean siphonOn = gamepad1.right_trigger > SIPHON_TRIGGER;
            boolean siphonReversed = gamepad1.right_bumper;
            siphon.setPower(siphonReversed ? -SIPHON_POWER : siphonOn ? SIPHON_POWER : 0.0);

            // Feeder direction: each press of L1 (left bumper) flips both feeders.
            if (gamepad1.leftBumperWasPressed()) {
                feedersFlipped = !feedersFlipped;
            }

            // Intake and both feeders: backward while L2 is held, forward otherwise.
            // Sent every loop, like the siphon, so if a hub blinks out for a moment they start
            // again by themselves instead of staying off for the rest of the match.
            intakeReversed = gamepad1.left_trigger > REVERSE_TRIGGER;
            double intakePower = intakeReversed ? -INTAKE_POWER : INTAKE_POWER;
            double feederPower = feedersFlipped ? -intakePower : intakePower;
            intake.setPower(intakePower);
            leftFeeder.setPower(feederPower);
            rightFeeder.setPower(feederPower);

            // Only gamepad 1 drives. Gamepad 2's sticks are never read, so it cannot move the robot.
            // Stick Y reads negative when pushed forward.
            double forward = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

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

            telemetry.addData("Sticks", "GP1 L(%+.2f,%+.2f) R(%+.2f)   (GP2 cannot drive)",
                    gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);
            telemetry.addData("Wheels", "FL %.2f  FR %.2f  BL %.2f  BR %.2f", fl, fr, bl, br);
            telemetry.addData("Siphon", siphonReversed ? "BACKWARD (R1 held)" : siphonOn ? "ON (R2 held)" : "off  (hold R2, R1 reverses)");
            telemetry.addData("Intake", intakeReversed ? "BACKWARD (L2 held)" : "forward  (hold L2 to reverse)");
            telemetry.addData("Feeders", "%s   power %+.1f   (%s)",
                    feedersFlipped ? "FLIPPED (L1 again = normal)" : "normal  (L1 flips)", feederPower, feederPorts);
            telemetry.addData("Flywheel", "%s  %.0f RPM wanted, %.0f now   [triangle up, cross down, %.0f-%.0f]",
                    flywheelOn ? "ON " : "OFF", flywheelRpm, measuredRpm, FLYWHEEL_MIN_RPM, FLYWHEEL_MAX_RPM);
            telemetry.addData("Gamepad 2", "flywheel only: square on/off, triangle +%.0f, cross -%.0f",
                    FLYWHEEL_STEP_RPM, FLYWHEEL_STEP_RPM);
            telemetry.addData("Camera", camera.status());
            telemetry.update();
        }
        camera.stop();
    }

    /** The hub and port a servo has in the Robot Configuration, such as "Control Hub servo 0". */
    private String port(CRServo servo) {
        Set<String> hubs = hardwareMap.getNamesOf(servo.getController());
        return (hubs.isEmpty() ? "hub" : hubs.iterator().next()) + " servo " + servo.getPortNumber();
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
            try {
                limelight.pipelineSwitch(CAMERA_PIPELINE);
            } catch (Exception e) {
                // The picture then comes from whichever pipeline the Limelight is on.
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

    /** Runs something on its own thread, one that never keeps the app alive. */
    private static void background(String name, Runnable work) {
        Thread thread = new Thread(work, name);
        thread.setDaemon(true);
        thread.start();
    }
}
