package org.firstinspires.ftc.teamcode;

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

import java.util.ArrayList;
import java.util.List;

/*
 * Odometry: a map of the whole field with the robot on it.
 *
 * INIT: X (square) picks the corner the robot starts in. The robot sits in that corner facing
 * along the audience / back wall, toward the other side of the field.
 *
 *   Left stick    moves the robot's dot on the map only. The robot does not move. Use it to put
 *                 the dot where the robot really is.
 *   Right stick   drives the robot (up = forward, sideways = strafe), smoothly: it waits
 *                 START_DELAY after you push, then speeds up and slows down gently. Only straight
 *                 lines: forward/back OR sideways, whichever the stick is pushed more, and the
 *                 encoders push it back if it slides off the line. It never turns: the IMU keeps
 *                 it facing the start direction and turns it back if it gets bumped. The dot follows it from the
 *                 wheel encoders. Every time you let go of the stick, that move is added to the
 *                 chain: the map draws each move joined to the one before, and the list shows
 *                 the last moves.
 *   Triangle (Y)  back to the start corner, the chain starts over.
 *
 * MAP: audience at the bottom, RED wall on the left. One column is 6 in., one row is 12 in.
 * The arrow is the robot (> ^ < v), o are the ends of moves, . is the chain between them.
 */
@TeleOp(name = "Odometry", group = "Test")
public class Odometry extends LinearOpMode {

    private static final double INCH_PER_TICK = Math.PI * 96 / 25.4 / 537.7;  // 96 mm wheels, 537.7 ticks/turn
    private static final double DOT_SPEED = 30.0;   // inches per second the left stick moves the dot
    private static final double HOLD_GAIN = 2.0;    // turn power per radian twisted off the start orientation
    private static final double MAX_POWER = 0.5;    // drive power with the right stick pushed all the way
    private static final double START_DELAY = 0.4;  // seconds the right stick is held before the robot moves
    private static final double RAMP = 1.0;         // power per second: 0 to full (0.5) in half a second
    private static final double LINE_GAIN = 0.05;   // power per inch slid off the line
    private static final double MAX_LINE_FIX = 0.15;
    private static final double FIELD = 144.0;
    private static final double CORNER = 9.0;       // robot center, inches from both walls in a corner
    private static final int COLS = 24;
    private static final int ROWS = 12;

    private static final String[] CORNERS = {"RED audience", "BLUE audience", "BLUE back", "RED back"};

    @Override
    public void runOpMode() {
        DcMotor[] wheels = {hardwareMap.get(DcMotor.class, "topleft"), hardwareMap.get(DcMotor.class, "topright"),
                hardwareMap.get(DcMotor.class, "bottomleft"), hardwareMap.get(DcMotor.class, "bottomright")};
        wheels[0].setDirection(DcMotorSimple.Direction.REVERSE);  // same as TeleOp
        wheels[2].setDirection(DcMotorSimple.Direction.REVERSE);
        wheels[3].setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor wheel : wheels) {
            wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        IMU imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);

        int corner = 0;
        while (opModeInInit()) {
            if (gamepad1.xWasPressed() | gamepad2.xWasPressed()) corner = (corner + 1) % 4;
            telemetry.addLine("Start corner: " + CORNERS[corner] + "   (X / square to change)");
            telemetry.addLine("Left stick moves the dot, right stick drives.");
            telemetry.update();
        }

        // Start corner in field inches (X from the RED wall, Y from the audience) and the heading
        // (0 = facing the BLUE wall, counter-clockwise positive): facing the far side wall.
        double startX = corner == 0 || corner == 3 ? CORNER : FIELD - CORNER;
        double startY = corner <= 1 ? CORNER : FIELD - CORNER;
        double startHeading = corner == 0 || corner == 3 ? 0 : Math.PI;

        double x = startX;
        double y = startY;
        imu.resetYaw();
        List<double[]> chain = new ArrayList<>();
        chain.add(new double[] {x, y});
        boolean driving = false;

        int[] prev = new int[4];
        double[] lastPower = new double[4];
        double[] evidence = new double[4];  // power x ticks: negative means that encoder counts backward
        for (int i = 0; i < 4; i++) prev[i] = wheels[i].getCurrentPosition();
        double forward = 0;  // drive power now, after the smoothing
        double strafe = 0;
        boolean sideways = false;  // the line now: sideways (strafe) or forward/back
        double offLine = 0;        // inches slid off that line, from the encoders
        ElapsedTime held = new ElapsedTime();  // how long the right stick has been pushed
        ElapsedTime loop = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = loop.seconds();
            loop.reset();
            double yaw = wrap(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
            double heading = startHeading + yaw;

            // Right stick drives the robot, like TeleOp's left stick. It never turns: the IMU
            // holds the start orientation all the time, even standing still, and turns it back
            // if it gets twisted (yaw > 0 = turned left, so turn right, and the other way round).
            // Smooth: the stick has to be held START_DELAY seconds before the robot moves, then the
            // power speeds up (and slows down after letting go) by at most RAMP per second.
            // Straight lines: only the stick's bigger direction counts (forward/back OR sideways),
            // and the encoders push it back onto its line if it slides off.
            double stickForward = -stick(gamepad1.right_stick_y, gamepad2.right_stick_y);
            double stickStrafe = stick(gamepad1.right_stick_x, gamepad2.right_stick_x);
            boolean stickPushed = Math.abs(stickForward) >= 0.05 || Math.abs(stickStrafe) >= 0.05;
            if (!stickPushed) held.reset();
            boolean go = held.seconds() >= START_DELAY;
            if (go) {
                boolean newSideways = Math.abs(stickStrafe) > Math.abs(stickForward);
                if (driving && newSideways != sideways) chain.add(new double[] {x, y});  // a corner
                sideways = newSideways;
            }
            double step = RAMP * dt;
            forward += Range.clip((go && !sideways ? stickForward * MAX_POWER : 0) - forward, -step, step);
            strafe += Range.clip((go && sideways ? stickStrafe * MAX_POWER : 0) - strafe, -step, step);
            // Line hold: only once the other direction has slowed to 0 after a corner.
            boolean onLine = driving && Math.abs(sideways ? forward : strafe) < 0.01;
            if (!onLine) offLine = 0;
            double fix = Range.clip(-offLine * LINE_GAIN, -MAX_LINE_FIX, MAX_LINE_FIX);
            double driveForward = forward + (sideways ? fix : 0);
            double driveStrafe = strafe + (sideways ? 0 : fix);
            double turn = !driving && Math.abs(yaw) < Math.toRadians(1) ? 0 : Range.clip(yaw * HOLD_GAIN, -0.4, 0.4);
            double[] power = {driveForward + driveStrafe + turn, driveForward - driveStrafe - turn,
                    driveForward - driveStrafe + turn, driveForward + driveStrafe - turn};
            double max = 1;
            for (double p : power) max = Math.max(max, Math.abs(p));
            for (int i = 0; i < 4; i++) wheels[i].setPower(power[i] / max);

            // Wheel encoders: how far each wheel rolled, flipping any encoder that counts backward.
            double[] d = new double[4];
            for (int i = 0; i < 4; i++) {
                int ticks = wheels[i].getCurrentPosition();
                int moved = ticks - prev[i];
                prev[i] = ticks;
                evidence[i] += lastPower[i] * moved;
                d[i] = (evidence[i] < 0 ? -moved : moved) * INCH_PER_TICK;
                lastPower[i] = power[i];
            }
            double dForward = (d[0] + d[1] + d[2] + d[3]) / 4;
            double dRight = (d[0] - d[1] - d[2] + d[3]) / 4;
            x += dForward * Math.cos(heading) + dRight * Math.sin(heading);
            y += dForward * Math.sin(heading) - dRight * Math.cos(heading);
            // How far off its line: sideways slide on a forward line, forward slide on a sideways
            // one, measured in the start orientation so a small twist doesn't count.
            offLine += sideways ? dForward * Math.cos(yaw) + dRight * Math.sin(yaw)
                    : -dForward * Math.sin(yaw) + dRight * Math.cos(yaw);

            // Left stick moves only the dot (and the end of the chain with it), field directions.
            double dotX = stick(gamepad1.left_stick_x, gamepad2.left_stick_x) * DOT_SPEED * dt;
            double dotY = -stick(gamepad1.left_stick_y, gamepad2.left_stick_y) * DOT_SPEED * dt;
            x = Range.clip(x + dotX, 0, FIELD);
            y = Range.clip(y + dotY, 0, FIELD);
            if (!driving) {
                double[] end = chain.get(chain.size() - 1);
                end[0] = x;
                end[1] = y;
            }

            // A move ends when the robot has slowed to a stop after letting go: it joins the chain.
            boolean pushed = Math.abs(forward) > 0.01 || Math.abs(strafe) > 0.01;
            if (driving && !pushed) chain.add(new double[] {x, y});
            driving = pushed;

            if (gamepad1.yWasPressed() | gamepad2.yWasPressed()) {
                x = startX;
                y = startY;
                imu.resetYaw();
                chain.clear();
                chain.add(new double[] {x, y});
            }

            telemetry.addData("Position", "X %.1f in from RED wall   Y %.1f in from audience", x, y);
            telemetry.addData("Heading", "%+.0f deg (0 = facing BLUE wall)", Math.toDegrees(wrap(heading)));
            telemetry.addData("Line", driving ? "%s, %.1f in off" : "stopped", sideways ? "sideways" : "forward/back", offLine);
            showMap(chain, x, y, Math.toDegrees(wrap(heading)));
            for (int i = Math.max(1, chain.size() - 4); i < chain.size(); i++) {
                double[] a = chain.get(i - 1);
                double[] b = chain.get(i);
                telemetry.addLine(String.format("Move %d: X %+.1f  Y %+.1f  (%.1f in)", i,
                        b[0] - a[0], b[1] - a[1], Math.hypot(b[0] - a[0], b[1] - a[1])));
            }
            telemetry.addLine("Left stick = move dot   Right stick = drive   Triangle = start over");
            telemetry.update();
        }
    }

    /** Draws the field with the chain of moves and the robot. */
    private void showMap(List<double[]> chain, double x, double y, double headingDeg) {
        char[][] map = new char[ROWS][COLS];
        for (int r = 0; r < ROWS; r++) {
            for (int c = 0; c < COLS; c++) map[r][c] = (r % 2 == 0 && c % 4 == 0) ? '+' : ' ';
        }
        // Each move as a line of dots, plus where the robot is now since the last move ended.
        for (int i = 0; i < chain.size(); i++) {
            double[] a = chain.get(i);
            double[] b = i + 1 < chain.size() ? chain.get(i + 1) : new double[] {x, y};
            for (double t = 0; t <= 1; t += 0.02) put(map, a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, '.');
        }
        for (double[] p : chain) put(map, p[0], p[1], 'o');
        put(map, x, y, Math.abs(headingDeg) <= 45 ? '>' : Math.abs(headingDeg) >= 135 ? '<' : headingDeg > 0 ? '^' : 'v');

        String border = "+" + new String(new char[COLS]).replace('\0', '-') + "+";
        telemetry.addLine(border);
        for (char[] row : map) telemetry.addLine("|" + new String(row) + "|");
        telemetry.addLine(border);
    }

    private static void put(char[][] map, double xIn, double yIn, char symbol) {
        int row = Range.clip(ROWS - 1 - (int) Math.floor(yIn / (FIELD / ROWS)), 0, ROWS - 1);
        int col = Range.clip((int) Math.floor(xIn / (FIELD / COLS)), 0, COLS - 1);
        map[row][col] = symbol;
    }

    /** One stick axis from both gamepads: whichever is pushed further wins. */
    private static double stick(float pad1, float pad2) {
        return Math.abs(pad1) >= Math.abs(pad2) ? pad1 : pad2;
    }

    private static double wrap(double radians) {
        while (radians > Math.PI) radians -= 2 * Math.PI;
        while (radians < -Math.PI) radians += 2 * Math.PI;
        return radians;
    }
}
