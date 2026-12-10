package org.firstinspires.ftc.teamcode;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamServer;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.json.JSONObject;

import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.net.HttpURLConnection;
import java.net.InetAddress;
import java.net.URL;
import java.util.Set;

/*
 * Turret test. The robot does not drive: this uses only the flywheel, the turret spinner and the camera.
 * Either gamepad works, and both motors stop the moment you let go.
 *
 *   R2 (right trigger)    flywheel FORWARD, held: spins at the flywheel RPM, 6000 from START.
 *   L2 (left trigger)     flywheel BACKWARD, held: the same RPM the other way.
 *                         Going straight from one way to the other, it first slows down below
 *                         REVERSE_BELOW_RPM, so the motor is never slammed into reverse at full speed.
 *   dpad right / left     flywheel RPM up / down by RPM_STEP (MIN_RPM to MAX_RPM = 6000)
 *   dpad down             R2 RPM from the camera distance (RPM_TABLE) on / off. OFF from START.
 *   L1 / R1 (bumpers)     turn the turret one way / the other, slowly
 *   AUTO-AIM              ON from START, no button needed: whenever the camera sees the picked tag
 *                         group, the turret spins toward it until it points at the middle of the
 *                         CELL, then holds there. L1 / R1 win over it while held.
 *   dpad up               switch auto-aim off / on
 *
 * ALLIANCE: this OpMode only locks onto RED tags (30-37). If both CELLS of that HIVE are in
 * view, it takes the one closest to where the turret already points. The other alliance's tags are
 * ignored. TestTurretBlue ("testturretblue") aims the same way at BLUE, but still has the older
 * flywheel controls (R2 only, camera table always on).
 *
 * CAMERA STREAM: on the Driver Hub, after INIT, menu (three dots) > Camera Stream, tap for each new
 * picture. It is the Limelight's own picture: found tags get a green box with their number.
 * The gamepad doesn't work while the Camera Stream is open.
 *
 * Auto-aim needs the Limelight to sit ON the turret, so the picture turns with it. The turret
 * turns 720 degrees with no limits, so auto-aim never gives up: with no tag in view the turret
 * waits where it is, and it turns again as soon as a tag comes into view.
 *
 * Robot Configuration names (they must match exactly, lowercase):
 *   flywheel         flywheel motor            Control Hub motor 0
 *   turretspinner    motor that turns turret   Control Hub motor 1
 *   limelight        Limelight 3A              a Control Hub USB port (2.0 or 3.0), shows as an
 *                                              "Ethernet Device" after Scan. Without it, only auto-aim is off.
 */
// The annotation is written out in full because this package has its own class called TeleOp.
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "testturretred", group = "Test")
public class TestTurretRed extends LinearOpMode {

    // The alliance: true = RED HIVE (tags 30-37), false = BLUE HIVE (tags 38-45).
    private static final boolean RED = true;
    private static final String ALLIANCE = RED ? "RED HIVE (tags 30-37)" : "BLUE HIVE (tags 38-45)";

    // Directions. Neither has been tested yet: if one runs the wrong way, flip it here.
    private static final DcMotorSimple.Direction FLYWHEEL = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction TURRET_SPINNER = DcMotorSimple.Direction.FORWARD;

    // How hard things spin, 0 to 1.

    // ---------------- FLYWHEEL RPM. The table is a PLACEHOLDER: replace it with test shots. ----------------
    // {inches from the camera to the CELL's tags, flywheel RPM}. Between two rows it blends them;
    // closer than the first row uses the first, further than the last uses the last.
    private static final double[][] RPM_TABLE = {
            {30, 2600},
            {45, 2900},
            {60, 3200},
            {75, 3500},
            {90, 3800},
    };
    private static final double DEFAULT_RPM = 6000;        // flywheel RPM at START, both ways (R2 and L2)
    private static final double MAX_RPM = 6000;            // the goBILDA 6000 RPM motor's top speed with no load
    private static final double MIN_RPM = 500;
    private static final double RPM_STEP = 250;            // each press of dpad right / left
    private static final double REVERSE_BELOW_RPM = 500;   // switching ways: let go of power until slower than this
    private static final double FLYWHEEL_TICKS_PER_REV = 28; // goBILDA 5202 motor encoder, as in Auto3
    private static final double TURRET_SPINNER_POWER = 0.3;  // while L1 or R1 is held; low on purpose

    // ---------------- AUTO-AIM. Start gentle, raise once it works. ----------------
    // Which way + power turns the picture. Hold R1 with a tag in view and read the "Direction check"
    // line: it says whether this should be +1 or -1. Wrong sign = it turns away from the tag.
    private static final int AIM_DIRECTION = +1;
    private static final double AIM_GAIN = 0.015;       // power per degree off (20 deg off = 0.3)
    private static final double AIM_MAX_POWER = 0.3;    // never faster than this while aiming
    private static final double AIM_MIN_POWER = 0.12;   // enough to get the turret moving at all
    private static final double AIM_DEADBAND = 1.0;     // degrees: closer than this counts as on target
    private static final double AIM_OFFSET = 0.0;       // degrees: where the shots really go, if the
                                                        // camera sits beside the launcher (+ = right)
    private static final double LOST_SECONDS = 0.25;    // no tag in a new picture for this long: stop

    // ---------------- CAMERA: the same tag slot and settings as Auto3 ----------------
    private static final String CAMERA_NAME = "limelight";
    private static final int PIPE_TAGS = 1;
    private static final double TAG_DOWNSCALE = 1;
    // The brightness of the tag slot (exposure, gain) is stored on the camera and tuned with Camera
    // Detection's TAG TUNER; this file no longer writes it (it wrote 1500 and 30, undoing any tuning).
    // HIVE tags 30-45, 4 per CELL in a row, this many inches along the row from the CELL's middle.
    private static final double[] TAG_PLACE = {-6.5, -2.75, 2.75, 6.5};
    private static final String[] CELLS = {"RED SCORING", "RED AUDIENCE", "BLUE AUDIENCE", "BLUE SCORING"};

    private Limelight3A limelight;
    private Picture picture;  // the Camera Stream, or null
    private final int[] groupTags = new int[4];  // tags of each group in the newest picture

    @Override
    public void runOpMode() {
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        DcMotor turretSpinner = hardwareMap.get(DcMotor.class, "turretspinner");

        flywheel.setDirection(FLYWHEEL);
        turretSpinner.setDirection(TURRET_SPINNER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);        // coast down, as in TeleOp
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);                  // the hub holds the RPM
        turretSpinner.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);   // stay where it was left
        turretSpinner.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretSpinner.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);           // only to show the count

        // Where the Robot Configuration really has each motor. Read once, shown the whole time.
        String flywheelPort = port(flywheel);
        String turretPort = port(turretSpinner);

        String cameraSetup;
        limelight = hardwareMap.tryGet(Limelight3A.class, CAMERA_NAME);
        if (limelight == null) {
            cameraSetup = "NO \"" + CAMERA_NAME + "\" in the Robot Configuration: auto-aim is off. "
                    + "Plug the Limelight into a Control Hub USB port, Scan, name the Ethernet Device " + CAMERA_NAME;
        } else {
            telemetry.addLine("Setting up the camera...");
            telemetry.update();
            limelight.setPollRateHz(100);
            limelight.start();
            String type = makeTagPipeline();
            picture = new Picture(limelightAddress());
            CameraStreamServer.getInstance().setSource(picture);  // the SDK drops it when the OpMode ends
            cameraSetup = "pipe_fiducial".equals(type) ? "slot " + PIPE_TAGS + " finds AprilTags"
                    : "slot " + PIPE_TAGS + " is \"" + type + "\", NOT AprilTags: auto-aim will see no tags";
        }

        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("Turret test. Both motors stop when you let go.");
            telemetry.addLine(String.format("R2: flywheel forward, L2: backward, at %.0f RPM (dpad right / left: up / down).", DEFAULT_RPM));
            telemetry.addLine("dpad down: RPM from the camera distance on/off (off).  L1 / R1: turn the turret.  AUTO-AIM is on (dpad up: off/on).");
            telemetry.addData("Aim at", ALLIANCE);
            telemetry.addData("Camera", cameraSetup);
            telemetry.addLine(picture == null ? "" : "Camera Stream: menu > Camera Stream (tap for a new picture)");
            telemetry.addData("flywheel", "%s   (plan: Control Hub motor 0)", flywheelPort);
            telemetry.addData("turretspinner", "%s   (plan: Control Hub motor 1)", turretPort);
            telemetry.update();
            sleep(50);
        }

        double distance = Double.NaN;  // inches from the camera to the CELL's tags, last measured
        double lastPictureTime = -1;  // Limelight time stamp of the last picture used
        double lastSeen = -100;       // our clock when a CELL was last seen
        double aimError = 0;          // degrees: + = CELL is right of where the turret points
        String aimLine = "no CELL seen yet";
        String tagsLine = "";
        boolean autoOn = true;        // dpad up switches it
        boolean dpadUpWas = false;
        double setRpm = DEFAULT_RPM;  // dpad right / left change it
        boolean useTable = false;     // dpad down switches it: R2 RPM from the camera distance
        boolean dpadRightWas = false, dpadLeftWas = false, dpadDownWas = false;
        double lastManualPower = 0, lastManualError = Double.NaN, dirEvidence = 0;

        while (opModeIsActive()) {
            double now = getRuntime();

            // ---- Camera: use each new picture once.
            LLResult result = limelight == null ? null : limelight.getLatestResult();
            boolean newPicture = result != null && result.getTimestamp() != lastPictureTime;
            if (newPicture) {
                lastPictureTime = result.getTimestamp();
                StringBuilder tags = new StringBuilder();
                double[] found = findCell(result, tags);
                tagsLine = tags.length() == 0 ? "none" : tags.toString();
                if (found != null) {
                    aimError = found[1] - AIM_OFFSET;
                    if (!Double.isNaN(found[3])) {
                        distance = found[3];  // the robot can't move, so the last one stays good
                    }
                    lastSeen = now;
                    aimLine = String.format("%s, %d of 4 tags, %+.1f deg off", CELLS[(int) found[0]], (int) found[2], aimError);
                }
            }
            boolean cellSeen = now - lastSeen < LOST_SECONDS;
            if (!cellSeen) {
                aimLine = limelight == null ? "no camera" : "no " + ALLIANCE + " tags in view";
            }

            // ---- Flywheel RPM: dpad right / left change it, dpad down picks the camera table for R2.
            boolean dpadRight = gamepad1.dpad_right || gamepad2.dpad_right;
            boolean dpadLeft = gamepad1.dpad_left || gamepad2.dpad_left;
            boolean dpadDown = gamepad1.dpad_down || gamepad2.dpad_down;
            if (dpadRight && !dpadRightWas) {
                setRpm = Math.min(MAX_RPM, setRpm + RPM_STEP);
            }
            if (dpadLeft && !dpadLeftWas) {
                setRpm = Math.max(MIN_RPM, setRpm - RPM_STEP);
            }
            if (dpadDown && !dpadDownWas) {
                useTable = !useTable;
            }
            dpadRightWas = dpadRight;
            dpadLeftWas = dpadLeft;
            dpadDownWas = dpadDown;
            boolean fromTable = useTable && !Double.isNaN(distance);
            double forwardRpm = fromTable ? Math.min(MAX_RPM, rpmFor(distance)) : setRpm;

            // ---- Flywheel way: R2 forward, L2 backward, on either gamepad. Squeezed further wins.
            double r2 = Math.max(gamepad1.right_trigger, gamepad2.right_trigger);
            double l2 = Math.max(gamepad1.left_trigger, gamepad2.left_trigger);
            int way = Math.max(r2, l2) <= 0.2 ? 0 : r2 >= l2 ? 1 : -1;  // +1 forward, -1 backward, 0 off
            double targetRpm = way < 0 ? setRpm : forwardRpm;  // backward never uses the camera table
            double rpm = flywheel.getVelocity() * 60 / FLYWHEEL_TICKS_PER_REV;  // + forward, - backward

            // ---- Turret: L1 / R1 first, then auto-aim.
            boolean l1 = gamepad1.left_bumper || gamepad2.left_bumper;
            boolean r1 = gamepad1.right_bumper || gamepad2.right_bumper;
            boolean dpadUp = gamepad1.dpad_up || gamepad2.dpad_up;
            if (dpadUp && !dpadUpWas) {
                autoOn = !autoOn;
            }
            dpadUpWas = dpadUp;
            boolean aiming = autoOn && limelight != null;
            double turretPower;
            String turretBy;

            if (l1 != r1) {
                turretPower = r1 ? TURRET_SPINNER_POWER : -TURRET_SPINNER_POWER;
                turretBy = r1 ? "R1" : "L1";
                // Learn the direction sign: with + power, does the CELL move left (error goes down)?
                if (newPicture && cellSeen && !Double.isNaN(lastManualError) && lastManualPower == turretPower) {
                    dirEvidence += Math.signum(turretPower) * (lastManualError - aimError);
                }
                lastManualError = cellSeen ? aimError : Double.NaN;
                lastManualPower = turretPower;
            } else if (aiming && cellSeen) {
                turretBy = "auto-aim";
                if (Math.abs(aimError) < AIM_DEADBAND) {
                    turretPower = 0;  // on target: hold
                } else {
                    double power = Math.max(AIM_MIN_POWER, Math.min(AIM_MAX_POWER, AIM_GAIN * Math.abs(aimError)));
                    turretPower = AIM_DIRECTION * Math.signum(aimError) * power;
                }
                lastManualError = Double.NaN;
            } else {
                turretPower = 0;
                turretBy = aiming ? "auto-aim: waiting for a tag" : "nothing held";
                lastManualError = Double.NaN;
            }

            // Sent every loop, so letting go stops the motor at once.
            String flywheelState;
            if (way == 0) {
                flywheel.setPower(0);  // let go: coast down
                flywheelState = "off";
            } else if (rpm * way < -REVERSE_BELOW_RPM) {
                flywheel.setPower(0);  // still spinning the other way: slow down first, then turn around
                flywheelState = (way > 0 ? "R2" : "L2") + " held, slowing down before turning the other way";
            } else {
                flywheel.setVelocity(way * targetRpm * FLYWHEEL_TICKS_PER_REV / 60);
                flywheelState = way > 0 ? "R2 held, FORWARD" : "L2 held, BACKWARD";
            }
            turretSpinner.setPower(turretPower);

            String aimState = !aiming ? (limelight == null ? "off: no camera" : "OFF (dpad up turns it on)")
                    : !cellSeen ? "waiting for " + ALLIANCE + " tags"
                    : Math.abs(aimError) < AIM_DEADBAND ? "ON TARGET" : "turning toward the tags";
            telemetry.addData("AUTO-AIM", aimState);
            telemetry.addData("Aim at", ALLIANCE);
            telemetry.addData("CELL", aimLine);
            telemetry.addData("Tags (id tx)", tagsLine);
            telemetry.addData("Groups seen", "RED SCORING %d   RED AUDIENCE %d   BLUE AUDIENCE %d   BLUE SCORING %d   (of 4 tags)",
                    groupTags[0], groupTags[1], groupTags[2], groupTags[3]);
            telemetry.addData("Distance", Double.isNaN(distance) ? "not measured yet"
                    : String.format("%.0f in. from the camera to the CELL's tags (table: %.0f RPM)", distance, rpmFor(distance)));
            telemetry.addData("flywheel", "%s   %s", flywheelPort, flywheelState);
            telemetry.addData("flywheel RPM", "target %.0f (%s)   now %+.0f",
                    targetRpm, way >= 0 && fromTable ? "camera table, dpad down: off" : "dpad right / left"
                            + (useTable && way >= 0 ? ", table waits for a distance" : ""), rpm);
            if (way != 0 && targetRpm > 0.9 * MAX_RPM) {
                telemetry.addLine("6000 RPM is this motor's top speed with nothing on it: a little lower with the flywheel on is normal.");
            }
            telemetry.addData("turretspinner", "%s   power %+.2f   by %s", turretPort, turretPower, turretBy);
            telemetry.addData("Turret encoder", "%d ticks (stays 0 = no encoder cable)", turretSpinner.getCurrentPosition());
            telemetry.addData("Direction check", Math.abs(dirEvidence) < 2
                    ? "hold R1 or L1 with a CELL in view to check AIM_DIRECTION (now " + AIM_DIRECTION + ")"
                    : String.format("AIM_DIRECTION should be %+d (it is %+d)%s", dirEvidence > 0 ? 1 : -1, AIM_DIRECTION,
                        (dirEvidence > 0 ? 1 : -1) == AIM_DIRECTION ? ": OK" : ": CHANGE IT"));
            telemetry.addData("Camera", "%s   %s", cameraSetup, result == null ? "no pictures"
                    : String.format("slot %d, picture %.0f ms old", result.getPipelineIndex(), result.getStaleness() * 1.0));
            telemetry.update();
        }

        flywheel.setPower(0);
        turretSpinner.setPower(0);
        if (picture != null) {
            picture.stop();
        }
        if (limelight != null) {
            limelight.stop();
        }
    }

    /**
     * Finds the CELL to aim at in one picture: {cell 0-3, degrees right of the crosshair to its middle,
     * tags seen, inches from the camera (NaN if no 3D)}, or null. The middle comes from the line through the CELL's tags (tx against their
     * place along the row) taken back to place 0, so seeing only one end of the row still aims at the
     * middle. With one tag it aims at that tag. Of our alliance's CELLS it takes the one closest to where
     * the turret already points, so it doesn't jump between CELLS.
     */
    private double[] findCell(LLResult result, StringBuilder tags) {
        java.util.Arrays.fill(groupTags, 0);
        if (result.getPipelineIndex() != PIPE_TAGS || !result.isValid()) {
            return null;
        }
        double[] n = new double[4], sumPlace = new double[4], sumTx = new double[4];
        double[] sumPP = new double[4], sumPT = new double[4], sumDist = new double[4], nDist = new double[4];
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            double tx = tag.getTargetXDegrees();
            tags.append(String.format("%d %+.1f  ", id, tx));
            if (id < 30 || id > 45) continue;  // not a HIVE tag
            int cell = (id - 30) / 4;
            groupTags[cell]++;
            if (RED != (cell < 2)) continue;  // the other alliance's HIVE
            double place = TAG_PLACE[(id - 30) % 4];
            n[cell]++;
            sumPlace[cell] += place;
            sumTx[cell] += tx;
            sumPP[cell] += place * place;
            sumPT[cell] += place * tx;
            if (tag.getTargetPoseCameraSpace() != null) {  // straight-line distance from the lens
                Position pos = tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
                double d = Math.sqrt(pos.x * pos.x + pos.y * pos.y + pos.z * pos.z);
                if (d > 1) {
                    sumDist[cell] += d;
                    nDist[cell]++;
                }
            }
        }
        double[] best = null;
        for (int cell = 0; cell < 4; cell++) {
            if (n[cell] == 0) continue;
            double meanPlace = sumPlace[cell] / n[cell], meanTx = sumTx[cell] / n[cell];
            double spread = sumPP[cell] - n[cell] * meanPlace * meanPlace;
            double middle = meanTx;
            if (spread > 1e-6) {  // 2 or more tags: follow the row back to its middle
                double slope = (sumPT[cell] - n[cell] * meanPlace * meanTx) / spread;
                middle = meanTx - slope * meanPlace;
            }
            if (best == null || Math.abs(middle - AIM_OFFSET) < Math.abs(best[1] - AIM_OFFSET)) {
                best = new double[]{cell, middle, n[cell], nDist[cell] > 0 ? sumDist[cell] / nDist[cell] : Double.NaN};
            }
        }
        return best;
    }

    /** Makes Limelight slot PIPE_TAGS the HIVE tag finder, like Auto3. Returns its type as the camera reports it. */
    private String makeTagPipeline() {
        limelight.pipelineSwitch(PIPE_TAGS);
        sleep(500);
        if (!"pipe_fiducial".equals(pipelineType())) {
            setPipeline("{\"pipeline_type\":\"pipe_fiducial\"}");
            limelight.reloadPipeline();  // a changed type only starts after a reload
            sleep(1000);
        }
        setPipeline("{\"desc\":\"tags\",\"fiducial_size\":82.55,\"fiducial_resdiv\":" + TAG_DOWNSCALE + "}");
        return pipelineType();
    }

    private String pipelineType() {
        try {
            return String.valueOf(limelight.getStatus().getPipelineType());
        } catch (Exception e) {
            return "unknown";
        }
    }

    /** The SDK has this but keeps it private, so it is called by name (as in Auto3). */
    private void setPipeline(String json) {
        try {
            Method update = Limelight3A.class.getDeclaredMethod("updatePipeline", JSONObject.class, boolean.class);
            update.setAccessible(true);
            update.invoke(limelight, new JSONObject(json), true);
        } catch (Exception e) {
            // the camera keeps what it had; the INIT screen shows the type
        }
    }

    /** The flywheel RPM for a distance, blended between the two nearest rows of RPM_TABLE. */
    private static double rpmFor(double inches) {
        if (inches <= RPM_TABLE[0][0]) return RPM_TABLE[0][1];
        for (int i = 1; i < RPM_TABLE.length; i++) {
            if (inches <= RPM_TABLE[i][0]) {
                double part = (inches - RPM_TABLE[i - 1][0]) / (RPM_TABLE[i][0] - RPM_TABLE[i - 1][0]);
                return RPM_TABLE[i - 1][1] + part * (RPM_TABLE[i][1] - RPM_TABLE[i - 1][1]);
            }
        }
        return RPM_TABLE[RPM_TABLE.length - 1][1];
    }

    /** The hub and port a motor has in the Robot Configuration, such as "Control Hub motor 0". */
    private String port(DcMotor motor) {
        Set<String> hubs = hardwareMap.getNamesOf(motor.getController());
        return (hubs.isEmpty() ? "hub" : hubs.iterator().next()) + " motor " + motor.getPortNumber();
    }

    /** The Limelight's network address: the SDK keeps it inside, else the usual one (as in CameraDetection). */
    private String limelightAddress() {
        try {
            Field field = Limelight3A.class.getDeclaredField("inetAddress");
            field.setAccessible(true);
            return ((InetAddress) field.get(limelight)).getHostAddress();
        } catch (Exception e) {
            return "172.29.0.1";
        }
    }

    /**
     * Reads the Limelight's video (port 5800, a stream of JPEG pictures) in the background and hands
     * the newest picture to the Driver Hub Camera Stream. Same as CameraDetection.Picture.
     */
    private static class Picture implements CameraStreamSource {
        private final String url;
        private volatile boolean running = true;
        private volatile byte[] newest;

        Picture(String address) {
            url = "http://" + address + ":5800";
            Thread thread = new Thread(this::read);
            thread.setDaemon(true);
            thread.start();
        }

        void stop() {
            running = false;
        }

        private void read() {
            while (running) {
                try {
                    HttpURLConnection connection = (HttpURLConnection) new URL(url).openConnection();
                    connection.setConnectTimeout(2000);
                    connection.setReadTimeout(2000);
                    InputStream in = new BufferedInputStream(connection.getInputStream());
                    ByteArrayOutputStream jpeg = new ByteArrayOutputStream();
                    boolean inPicture = false;
                    int previous = -1;
                    int b;
                    while (running && (b = in.read()) != -1) {
                        if (!inPicture && previous == 0xFF && b == 0xD8) {  // a JPEG starts
                            inPicture = true;
                            jpeg.reset();
                            jpeg.write(0xFF);
                        }
                        if (inPicture) {
                            jpeg.write(b);
                            if (previous == 0xFF && b == 0xD9) {  // and ends
                                inPicture = false;
                                newest = jpeg.toByteArray();
                            }
                        }
                        previous = b;
                    }
                    connection.disconnect();
                } catch (Exception e) {
                    try {
                        Thread.sleep(1000);  // Limelight not ready yet: try again
                    } catch (InterruptedException stop) {
                        return;
                    }
                }
            }
        }

        @Override
        public void getFrameBitmap(Continuation<? extends Consumer<Bitmap>> continuation) {
            byte[] jpeg = newest;
            Bitmap bitmap = jpeg == null ? null : BitmapFactory.decodeByteArray(jpeg, 0, jpeg.length);
            continuation.dispatch(consumer -> consumer.accept(bitmap));
        }
    }
}
