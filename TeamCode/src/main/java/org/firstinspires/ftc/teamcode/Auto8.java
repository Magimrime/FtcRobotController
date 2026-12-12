package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * AUTO8 RED GARDEN PARK (Jin, 2026-12-12: "auto 8 starts on the red side on the side of the garden,
 * assuming the hive is up (DO NOT USE CAMERA ANYWHERE), shoot 4 balls (the way the bot usually shoots,
 * forward, reverse, forward) and then waits 10 seconds before going forward under the hive, and then
 * left, making its way to the parking spot to park. use the pinpoint odometry like in auto7").
 *
 * RED ONLY, AUDIENCE WALL ONLY: tile C1, the wall the red GARDEN is on. Put the robot down as for
 * Auto6 / Auto7 there: front (intake) FLAT on the audience wall, back (launcher) toward the red HIVE,
 * the launcher pointing at the AUDIENCE-wall CELL (the one straight behind it, X 59).
 *
 *   1. SHOOT 4 at the AUDIENCE-wall CELL, from exactly where the drive team put it (no turn, no slide),
 *      the usual way (Auto6's shootHere): siphon forward one turn, back a quarter, forward half a turn.
 *      The flywheel spins up from START and goes off after the volley.
 *   2. WAIT WAIT_SECONDS (10 s), still on the wall. The last PRESS_SECONDS of it, it pushes into the wall
 *      so it sits flat for the long straight drive.
 *   3. FORWARD UNDER THE HIVE: straight away from the audience wall along X = UNDER_X (60, the start
 *      spot's X, right under our CELLs), launcher first, to PAST_Y (114, the lane between the HIVE and
 *      the opposite wall: the robot is all the way past the HIVE frame there). It never turns: it drives
 *      backward, slower (NEAR_POWER) where the HIVE frame is next to it.
 *   4. LEFT TO PARK: across toward the red alliance wall (left, seen from behind the launcher, or on the
 *      field drawing with the red wall at the bottom: down) into the LOADING ZONE on tile A5: Auto6's
 *      PARK_SPOT (X 14, Y 114), the robot's side in the zone, touching no wall. That last move is Auto6's
 *      goTo (planned, hit checks, re-plans).
 *
 * SQUARE in INIT picks the route for 3 + 4: UNDER THE HIVE (the default, as Jin asked) or ROUND THE HIVE
 * (Auto6's park route: down the lanes, round the HIVE frame, no driving under it). Auto5's run 6 (Jin,
 * 2026-11-22: "the bot is always hitting the center structure") was on this same line under the HIVE,
 * so if it hits something there, pick ROUND.
 *
 * BLOCKED UNDER THE HIVE: if something stops it before it is past the HIVE (the HIVE's middle, a CELL
 * that hangs low, a robot), it backs out to the lane in front of the audience wall and goes round the
 * HIVE to the LOADING ZONE, if that still fits in the 30 s (ROUND_IF_BLOCKED). Else it stays where it
 * is: off the wall, so LEAVE still scores.
 *
 * NO CAMERA ANYWHERE: the Limelight is never asked for (not even looked up in the configuration). The
 * HIVE is taken as set up normally (the AUDIENCE-wall CELL up); nothing is checked.
 *
 * POSITION: the Pinpoint (pods + Control Hub IMU heading), as Auto7. CROSS in INIT switches to the
 * wheel encoders. All the odometry, pod checks and settings are Auto6's (top of Auto6.java).
 *
 * The INIT screen draws the route on the field (audience at the bottom, red wall on the left) and runs a
 * marker along it. CIRCLE, TRIANGLE and DPAD do nothing here. Run log: auto6-log-N.csv, as Auto6.
 */
@Autonomous(name = "Auto8 Red Garden Park", group = "Robot", preselectTeleOp = "TeleOp")
public class Auto8 extends Auto6 {

    // ================================================================ SETTINGS
    static final double WAIT_SECONDS = 10;           // after the volley, before it drives (Jin)
    static final double UNDER_X = NEAR_SPOT[0];       // 60: the line under the HIVE. Its legs are at X 47.3, the midline at 72
    static final double PAST_Y = PARK_SPOT[1];        // 114.2: past the HIVE frame (ends at Y 91.5) by 14 in., in line with the park spot
    static final boolean UNDER_FIRST = true;          // the SQUARE pick before anyone presses it: true = under the HIVE
    static final boolean ROUND_IF_BLOCKED = true;     // blocked before it is past the HIVE: back out and go round it to park
    // The last PRESS_SECONDS of the wait it pushes its front into the audience wall (START_PRESS_POWER), so it
    // sits flat before the long straight drive (then Auto6's sitFlatBeforeLeaving adds half a second and puts
    // the heading right). Under the HIVE there are only about 3.3 in. on each side (HIVE leg, midline): a
    // heading 2 deg off is 3.7 in. sideways after the 106 in. (Simulator: a robot put down 5 deg crooked
    // crossed the midline by 3 in. with the half second alone.)
    static final double PRESS_SECONDS = 1.0;

    // Seconds each step takes (simulator, Pinpoint), for the INIT preview and the clock rule.
    static final double T_SHOOT_8 = 4.1;   // flywheel up from START, 4 balls
    static final double T_UNDER = 4.6;     // sit flat on the wall, then 106 in. backward under the HIVE (slower beside the frame)
    static final double T_LEFT = 2.6;      // 46 in. sideways into the LOADING ZONE
    static final double T_ROUND = 6.5;     // ROUND: sit flat, then Auto6's park route round the HIVE

    boolean underHive = UNDER_FIRST;  // the SQUARE pick
    List<PlanStep> plan8;             // the plan drawn in INIT (planning the round route takes a moment: once per pick)
    boolean plan8Under;

    // ================================================================ THE HOOKS AUTO7 ALSO USES

    @Override
    protected boolean noCamera() {
        return true;
    }

    @Override
    protected String title() {
        return "AUTO8 RED GARDEN PARK";
    }

    /** The Pinpoint by default, as Auto7 (CROSS still switches to the wheel encoders). */
    @Override
    protected boolean pinpointFirst() {
        return true;
    }

    // ================================================================ INIT

    /** Always red, always the audience-wall spot (the GARDEN's wall), the CELL there taken as up. CROSS and SQUARE work. */
    @Override
    void readPicks() {
        blue = false;
        startAtAudience = true;
        squarePick = 1;
        startSpot = NEAR;
        upPick = PICK_NEAR;
        if (gamepad1.xWasPressed() | gamepad2.xWasPressed()) {  // x = SQUARE. Single | so both are read
            underHive = !underHive;
        }
        if (gamepad1.aWasPressed() | gamepad2.aWasPressed()) {  // a = CROSS
            usePinpoint = !usePinpoint;
            startOdometry(spotPose(NEAR));
        }
    }

    /** Auto8's plan, for the INIT map and its preview. */
    static List<PlanStep> planFor8(boolean under) {
        List<PlanStep> plan = new ArrayList<>();
        plan.add(new PlanStep("shoot 4", T_SHOOT_8));
        plan.add(new PlanStep(String.format(Locale.US, "wait %.0f s", WAIT_SECONDS), WAIT_SECONDS));
        if (under) {
            plan.add(new PlanStep("under the HIVE", T_UNDER, new double[][] {{NEAR_SPOT[0], NEAR_SPOT[1]}, {UNDER_X, PAST_Y}}));
            plan.add(new PlanStep("left to PARK", T_LEFT, new double[][] {{UNDER_X, PAST_Y}, {PARK_SPOT[0], PARK_SPOT[1]}}));
        } else {
            plan.add(new PlanStep("round the HIVE to PARK", T_ROUND, route(NEAR_SPOT, PARK_SPOT)));
        }
        return plan;
    }

    @Override
    void showInit() {
        if (plan8 == null || plan8Under != underHive) {
            plan8 = planFor8(underHive);
            plan8Under = underHive;
            previewClock.reset();
        }
        List<PlanStep> plan = plan8;
        double total = 0;
        for (PlanStep s : plan) {
            total += s.seconds;
        }
        double loop = total / PREVIEW_SPEED + PREVIEW_PAUSE;
        double previewAt = Math.min(total, (previewClock.seconds() % loop) * PREVIEW_SPEED);
        double[] preview = planPose(plan, NEAR_SPOT[0], NEAR_SPOT[1], previewAt);
        boolean pin = usePinpoint && pinpoint != null && !pinpointOff;
        telemetry.addLine("######## " + title() + " + " + (pin ? "PINPOINT" : "WHEEL ENCODERS") + " ########");
        telemetry.addLine(">> RED  |  AUDIENCE WALL C1 (GARDEN side)  |  " + (underHive ? "UNDER THE HIVE" : "ROUND THE HIVE") + " <<");
        showMap(plan, UP_NEAR, preview);
        telemetry.addLine(String.format(Locale.US, "@ preview of the plan: %4.1f s of %.1f   now: %s",
                previewAt, total, plan.get((int) preview[2]).word));
        telemetry.addLine("   SQUARE route:          " + (underHive ? "[UNDER THE HIVE]  round the hive" : " under the hive  [ROUND THE HIVE]"));
        telemetry.addLine("   CROSS (X) position by: " + (usePinpoint ? " wheel encoders  [PINPOINT]" : "[WHEEL ENCODERS]  pinpoint")
                + (usePinpoint && pinpoint == null ? "   (NO pinpoint in the configuration: wheel encoders)" : ""));
        telemetry.addLine("   red, audience wall only: CIRCLE / TRIANGLE / DPAD do nothing here");
        telemetry.addLine("CHECK: robot on tile C1, front FLAT on the AUDIENCE wall, back to the RED HIVE,");
        telemetry.addLine("       launcher pointing at the AUDIENCE CELL: the 4 shots go from exactly here, no aiming");
        StringBuilder words = new StringBuilder();
        for (int i = 0; i < plan.size(); i++) {
            String word = plan.get(i).word;
            words.append(i > 0 ? " > " : "").append(i == (int) preview[2] ? "[" + word + "]" : word);
        }
        telemetry.addLine(String.format(Locale.US, "PLAN: %s (about %.1f s)", words, total));
        telemetry.addLine(underHive ? String.format(Locale.US, "NO CAMERA. Under the HIVE at X %.0f, launcher first. Blocked there: %s",
                UNDER_X, ROUND_IF_BLOCKED ? "backs out, round the HIVE to park" : "stays")
                : "NO CAMERA. Round the HIVE down the lanes, as Auto6 parks");
        telemetry.addData("Odometry", odometryLine());
        if (pinpoint != null) {
            telemetry.addData("Pods", "X %d  Y %d (push it forward: X goes up; to its left: Y goes up)",
                    pinpoint.getEncoderX() * (X_POD_DIRECTION == GoBildaPinpointDriver.EncoderDirection.REVERSED ? -1 : 1),
                    pinpoint.getEncoderY() * (Y_POD_DIRECTION == GoBildaPinpointDriver.EncoderDirection.REVERSED ? -1 : 1));
        }
        telemetry.addData("Turret", turretNote);
        if (!imuNote.isEmpty()) {
            telemetry.addData("IMU", imuNote);
        }
        telemetry.addData("Heading", "%+5.1f deg (start %.0f)   hub tilt %+.0f %+.0f (flat floor: 0 0)", wrapDegrees(heading),
                NEAR_SPOT[2], hubPitch, hubRoll);
        telemetry.update();
    }

    // ================================================================ AUTO

    @Override
    void runPlan() {
        startOdometry(spotPose(NEAR));
        flywheel.setVelocity(RPM * 28 / 60.0);
        spot = NEAR;
        wallX = NEAR_SPOT[0];
        held = 4;
        upBelief = UP_NEAR;
        upFrom = "Auto8: the field's normal setup, no camera";
        note(String.format(Locale.US, "Auto8: red, audience wall C1, shoot 4, wait %.0f s, %s", WAIT_SECONDS,
                underHive ? "under the HIVE, left to the LOADING ZONE" : "round the HIVE to the LOADING ZONE"));

        // 1. Shoot 4, from where it was put (TRUST_START: no turn, no slide), the usual siphon sequence.
        shootHere();
        flywheel.setVelocity(0);  // nothing more to shoot

        // 2. Wait on the wall, pushing into it at the end. It leaves earlier only if the drive would not fit otherwise.
        step(String.format(Locale.US, "wait %.0f s", WAIT_SECONDS));
        double drive = underHive ? T_UNDER + T_LEFT : T_ROUND;
        double leaveAt = Math.min(match.seconds() + WAIT_SECONDS, AUTO_SECONDS - drive - CLOCK_MARGIN);
        while (opModeIsActive() && match.seconds() < leaveAt) {
            updateOdometry();
            boolean press = match.seconds() > leaveAt - PRESS_SECONDS;
            pressing = press;  // the wheels slip on the wall: the pod checks skip it
            setWheels(press ? START_PRESS_POWER : 0, 0, 0);
            show(String.format(Locale.US, "waiting: %.1f s to go%s", leaveAt - match.seconds(), press ? ", pressing the wall flat" : ""));
        }
        setWheels(0, 0, 0);
        pressing = false;

        if (opModeIsActive() && underHive) {
            // 3. Forward under the HIVE (backward for the robot: launcher first), straight on from the start spot.
            step("forward under the HIVE");
            if (underTheHive() && opModeIsActive()) {
                // 4. Left into the LOADING ZONE.
                step("left to the LOADING ZONE");
                goTo(PARK_SPOT[0], PARK_SPOT[1]);
            }
        } else if (opModeIsActive()) {
            step("round the HIVE to the LOADING ZONE");
            sitFlatBeforeLeaving();
            goTo(PARK_SPOT[0], PARK_SPOT[1]);  // Auto6's park: planned down the lanes, round the HIVE frame
        }
        setWheels(0, 0, 0);
        step("done");
        while (opModeIsActive()) {  // keeps the debug screen up until AUTO ends
            updateOdometry();
            show("done");
        }
    }

    /**
     * Straight from the start spot to PAST_Y along UNDER_X. True when it got past the HIVE frame (the
     * next move is the one into the LOADING ZONE). Blocked before that: backs out and goes round the
     * HIVE to park itself (ROUND_IF_BLOCKED), and returns false.
     */
    boolean underTheHive() {
        sitFlatBeforeLeaving();  // half a second more into the start wall: Y and heading are sure before the long drive
        planX = posX;
        planY = posY;
        watchHits = true;
        hit = false;
        drivePath(new double[][] {{UNDER_X, PAST_Y}}, false);
        watchHits = false;
        if (!hit) {
            return true;
        }
        note(String.format(Locale.US, "  BLOCKED at X %.0f Y %.0f (%s)", hitX, hitY, hitNote));
        if (posY - ROBOT_HALF > HIVE_BOX[3]) {
            return true;  // already past the HIVE frame: on to the LOADING ZONE from here
        }
        bumps.add(new double[] {hitX + hitDirX * (ROBOT_HALF + 1), hitY + hitDirY * (ROBOT_HALF + 1)});
        // Back straight out toward the audience wall, to the lane in front of it (or a few inches if it is not that far yet).
        planX = posX;
        planY = posY;
        drivePath(new double[][] {{posX, posY > LANE_NEAR_Y + BACK_OFF ? LANE_NEAR_Y : posY - BACK_OFF}}, false);
        if (!ROUND_IF_BLOCKED) {
            note("  stays here (ROUND_IF_BLOCKED off): off the wall, LEAVE");
            return false;
        }
        if (timeLeft() < T_PARK_NEAR + CLOCK_MARGIN) {
            note(String.format(Locale.US, "  %.1f s left: no time to go round the HIVE, stays here (LEAVE)", timeLeft()));
            return false;
        }
        step("blocked: round the HIVE to the LOADING ZONE");
        goTo(PARK_SPOT[0], PARK_SPOT[1]);  // Auto6's park: planned down the lanes, round the HIVE frame
        return false;
    }
}
