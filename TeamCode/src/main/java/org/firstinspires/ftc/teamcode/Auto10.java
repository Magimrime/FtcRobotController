package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * AUTO10 OTHER SIDE (Jin, 2026-12-12: "make a new auto called auto 10. Make it as copy of auto 7, but
 * instead of returning to the same position after collecting from the garden, it goes to the opposite
 * side to shoot and then parks. Make sure odometry is active in the whole process").
 *
 * It is Auto7 No Camera (Auto6 with the Limelight left out): the same INIT picks (CIRCLE red, TRIANGLE
 * blue, DPAD start wall, SQUARE which CELL is up at START, CROSS Pinpoint or wheel encoders), the same
 * lanes, GARDEN corner, wall presses and park, the same settings at the top of Auto6.java and the same
 * run log (auto6-log-N.csv). What is different:
 *
 *   1. AFTER THE GARDEN IT SHOOTS FROM THE OTHER WALL. Auto7 goes back to the wall it shot from and
 *      shoots the same CELL again. Auto10 turns around in the lane corner by our alliance wall (the
 *      roomiest spot), drives up the lane along our wall and into the OTHER wall, shoots the CELL there,
 *      and parks in the LOADING ZONE (close by from there). Normal start, on our GARDEN's wall (red:
 *      AUDIENCE wall, tile C1; blue: OPPOSITE wall, tile D6):
 *          shoot here  >  GARDEN  >  across to the other wall  >  shoot there  >  park
 *      Start on the other wall (red C6, blue D1), with that wall's CELL picked as up (SQUARE):
 *          shoot here  >  across + GARDEN (ends on the GARDEN's wall, the other side)  >  shoot there  >  park
 *      With the CELL behind the start NOT up (SQUARE), it first crosses to shoot the CELL that is, as Auto7.
 *
 *   2. THE HIVE IS TAKEN AS TIPPED AFTER EVERY VOLLEY (Auto7: never tipped). That is what makes the other
 *      wall the place to shoot from: 4 POLLEN into the CELL that is up tip the HIVE, and the CELL at the
 *      other wall comes up. There is no camera to check it. If a volley does NOT tip the HIVE, the next
 *      one goes into a CELL that is down (no points). That is the price of not looking.
 *
 *   3. ODOMETRY THE WHOLE TIME. The Pinpoint (pods + Control Hub IMU heading, as Auto7) is what it starts
 *      with, and it positions the robot from INIT to the end of AUTO: every drive, every wall press, the
 *      volleys, the park and, unlike Auto6 / Auto7, the turns on the spot too (PODS_IN_TURNS). CROSS in
 *      INIT still switches to the wheel encoders, and the INIT title says which one is on. The wheels
 *      only fill in for a loop the Pinpoint gives no good reading (a FAULT_BAD_READ blip), or for the rest
 *      of the run if a pod is found broken (counts backward or nothing: Auto6's pod checks). The screen
 *      and the run log say so when that happens.
 */
@Autonomous(name = "Auto10 Other Side", group = "Robot", preselectTeleOp = "TeleOp")
public class Auto10 extends Auto6 {

    // ================================================================ SETTINGS (everything else is in Auto6.java)

    // Auto6 / Auto7 take the position from the wheel encoders while the robot turns on the spot
    // (TURN_POSITION_FROM_WHEELS, set before the pod offsets were known). The offsets are measured now
    // (79 / -176 mm; run log 15: a half turn moved the robot 1.20 in. by the pods, 1.18 by the wheels),
    // so Auto10 keeps the pods on it in the turns as well. false = Auto7's way.
    static final boolean PODS_IN_TURNS = true;
    // To the far wall: stop in the far lane straight in front of the shooting spot before the push into the
    // wall. Auto6's pressWall turns that corner at half power without stopping; the simulator's robot then
    // slid on 2-3 in. toward the midline and crossed it by up to 0.5 in. (4 of 24 typical-noise matches on the
    // Pinpoint; 0 with the stop, which costs about 0.3 s).
    static final boolean STOP_BEFORE_WALL = true;

    // Seconds, for the clock rule and the INIT preview. No camera: a volley is the flywheel coming up to
    // speed (from START: about 1.5 s) and the siphon's turns (2.6 s), no look and no tip check.
    // (Simulator, 2026-12-12, Pinpoint: first volley 4.0 s, later ones 2.7 s.)
    static final double T_FIRST_VOLLEY = 4.1, T_VOLLEY = 2.8;
    // GARDEN from our GARDEN's wall, then on to the OTHER wall: in front of the corner, into it, the slide,
    // back off, to the lane corner, turn around, up the lane along our wall, across, into the other wall.
    // (Simulator: 14.9 s; of that the trip from the corner to the other wall 7.7 s, the turn 1.6 s.)
    static final double T_GARDEN_OTHER = 15.0;

    // ================================================================ THE HOOKS AUTO7 ALSO USES

    @Override
    protected boolean noCamera() {
        return true;
    }

    @Override
    protected String title() {
        return "AUTO10 OTHER SIDE";
    }

    /** The Pinpoint by default (CROSS still switches to the wheel encoders). */
    @Override
    protected boolean pinpointFirst() {
        return true;
    }

    /** The SQUARE pick for the AUTO screen and the log: no camera here, so "nothing picked" is the normal setup. */
    @Override
    String pickName() {
        return squarePick == 1 ? "AUDIENCE" : squarePick == 2 ? "OPPOSITE" : "NORMAL";
    }

    // ================================================================ THE BRAIN

    /**
     * What to do next (used before START for the INIT plan, and in AUTO):
     *   Holding POLLEN: the CELL straight behind is up -> shoot. It is down -> cross to the other wall
     *       (once: with no camera, which CELL is up does not change while it holds POLLEN).
     *   Empty: the GARDEN once, ending on the wall of the CELL that is up now (after a volley: the other
     *       one, item 2 above). Used already, or no time for it AND the volley after it: finish (park).
     */
    static Act decide10(int spot, int held, boolean gardenUsed, int up, double timeLeft, boolean firstShot,
                        boolean crossedSinceShot) {
        if (up == UP_UNKNOWN) {
            up = UP_NEAR;  // the normal setup
        }
        int behind = spot == NEAR ? UP_NEAR : UP_FAR;  // the CELL straight behind the robot
        if (held > 0) {
            if (up == behind) {
                return fits(timeLeft, firstShot ? T_FIRST_VOLLEY : T_VOLLEY) ? Act.SHOOT : Act.FINISH;
            }
            if (crossedSinceShot) {
                return Act.FINISH;
            }
            return fits(timeLeft, T_CROSS + T_VOLLEY) ? Act.CROSS : Act.FINISH;
        }
        if (gardenUsed) {
            return Act.FINISH;
        }
        return fits(timeLeft, gardenTime(spot, up == UP_FAR ? FAR : NEAR) + T_VOLLEY) ? Act.GARDEN : Act.FINISH;
    }

    /** Seconds for the GARDEN from the wall at spot, ending pressed on the wall to (NEAR or FAR). */
    static double gardenTime(int spot, int to) {
        double back = spot == NEAR ? T_GARDEN : T_CROSS_GARDEN;  // Auto6's: ending on the GARDEN's (near) wall
        return to == FAR ? back - T_GARDEN + T_GARDEN_OTHER : back;
    }

    /** Auto10's whole plan for these picks, for the INIT screen (every volley tips the HIVE, every step its T_ time). */
    static List<PlanStep> planFor10(int start, int up) {
        List<PlanStep> plan = new ArrayList<>();
        int spot = start, held = 4;
        boolean garden = false, crossed = false;
        double t = 0;
        if (up == UP_UNKNOWN) up = UP_NEAR;
        for (int i = 0; i < 12; i++) {
            Act a = decide10(spot, held, garden, up, AUTO_SECONDS - t, t < 1, crossed);
            if (a == Act.FINISH) break;
            PlanStep s;
            if (a == Act.SHOOT) {
                s = new PlanStep(spot == NEAR ? "shoot near" : "shoot far", t < 1 ? T_FIRST_VOLLEY : T_VOLLEY);
                held = 0;
                crossed = false;
                up = up == UP_NEAR ? UP_FAR : UP_NEAR;  // taken as tipped: the other CELL is up
            } else if (a == Act.CROSS) {
                s = spot == NEAR ? new PlanStep("cross", T_CROSS, route(NEAR_SPOT, NEAR_CORNER, FAR_STAGE, FAR_SPOT))
                        : new PlanStep("cross", T_CROSS, route(FAR_SPOT, FAR_CORNER, NEAR_STAGE, NEAR_WALL));
                spot = spot == NEAR ? FAR : NEAR;
                crossed = true;
            } else {  // GARDEN
                int to = up == UP_FAR ? FAR : NEAR;
                double[][] getThere = spot == NEAR ? route(NEAR_SPOT, GARDEN_FRONT) : route(FAR_SPOT, FAR_CORNER, GARDEN_FRONT);
                double[][] in = {GARDEN_FRONT, {ROBOT_SIDE, ROBOT_HALF}};
                double[] off = {ROBOT_SIDE, ROBOT_HALF + LEAVE_WALL};
                double[][] out = to == FAR ? route(off, NEAR_CORNER, FAR_STAGE, FAR_SPOT) : route(off, GARDEN_STAGE, GARDEN_WALL);
                String word = (spot == NEAR ? "GARDEN" : "cross + GARDEN") + (to == FAR ? " to far wall" : "");
                s = new PlanStep(word, gardenTime(spot, to), getThere, in, out);
                spot = to;
                held = 4;
                garden = true;
            }
            plan.add(s);
            t += s.seconds;
        }
        if (parkFits(spot, AUTO_SECONDS - t)) {
            plan.add(spot == FAR ? new PlanStep("park", T_PARK_FAR, route(FAR_SPOT, PARK_SPOT))
                    : new PlanStep("park", T_PARK_NEAR, route(NEAR_SPOT, PARK_SPOT)));
        } else {
            plan.add(new PlanStep("LEAVE", T_LEAVE));
        }
        return plan;
    }

    // ================================================================ AUTO

    /** Auto6's runPlan with Auto10's brain. */
    @Override
    void runPlan() {
        startOdometry(spotPose(startSpot));
        flywheel.setVelocity(RPM * 28 / 60.0);  // stays on the whole time
        squareOnStartWall();  // (nothing with TRUST_START: the first volley goes from exactly where it was put)
        spot = startSpot;
        wallX = spotPose(startSpot)[0];
        held = 4;
        gardenUsed = false;
        crossedSinceShot = false;
        unseenOnce = stopShooting = false;
        tips = 0;
        upBelief = startUp();
        upFrom = upPick != PICK_CAMERA ? "driver's SQUARE pick" : "normal setup (no camera)";
        note("Auto10: odometry " + odometryLine() + (PODS_IN_TURNS ? ", pods in the turns too" : ""));

        while (opModeIsActive()) {
            Act next = decide10(spot, held, gardenUsed, upBelief, timeLeft(), match.seconds() < 1, crossedSinceShot);
            if (next == Act.FINISH || stopShooting) {
                break;
            }
            switch (next) {
                case SHOOT:
                    shootHere();
                    break;
                case CROSS:
                    cross();
                    crossedSinceShot = true;
                    checkArrived(spot);
                    break;
                case GARDEN:
                    collectGarden();
                    checkArrived(spot);
                    break;
                default:
                    break;
            }
        }
        finish();
        while (opModeIsActive()) {  // keeps the debug screen up, and odometry running, until AUTO ends
            updateOdometry();
            show("done");
        }
    }

    /** No camera, no tip check: the HIVE is taken as TIPPED, the other CELL is up now (item 2 at the top). */
    @Override
    void tipCheck(int shotAt) {
        upBelief = shotAt == UP_NEAR ? UP_FAR : UP_NEAR;
        tips++;
        upFrom = "no camera: taken as TIPPED, the other CELL is up";
        note("tip check: none (no camera), the HIVE is taken as TIPPED: next volley from the " + spotName(upBelief == UP_FAR ? FAR : NEAR));
    }

    boolean inGarden;   // Auto6's collectGarden is running
    boolean gardenOn;   // ... and it goes on to the OTHER wall afterwards (the CELL there is the one up)

    /**
     * Auto6's GARDEN (into the corner, the slide along the wall, the X / Y reset), but when the CELL that
     * is up now is at the far wall, its last move (back into the near wall) becomes the trip to the far
     * wall: see pressWall below. Everything else, and every later fix to Auto6's GARDEN, is Auto6's.
     */
    @Override
    void collectGarden() {
        gardenOn = upBelief == UP_FAR;
        inGarden = true;
        try {
            super.collectGarden();
        } finally {
            inGarden = false;
        }
        if (gardenOn) {
            spot = FAR;  // (Auto6 ends its GARDEN with spot = NEAR)
        }
    }

    /**
     * The one move Auto10 changes: the last thing Auto6's GARDEN does, backed off the near wall in the
     * GARDEN corner, is pressWall(NEAR, GARDEN_RETURN_X). Going on to the far wall instead: to the lane
     * corner by our alliance wall, turn around there (the front toward the far wall), up the lane along
     * our wall, across the far lane to straight in front of the shooting spot, STOP there (STOP_BEFORE_WALL),
     * then Auto6's push straight into the far wall.
     */
    @Override
    void pressWall(int which, double x) {
        if (inGarden && gardenOn && which == NEAR) {
            inGarden = false;
            step("GARDEN done: across to the " + spotName(FAR));
            turnAt(NEAR_CORNER[0], NEAR_CORNER[1], 90);
            which = FAR;
            x = FAR_SHOT_X;
        }
        if (which == FAR && STOP_BEFORE_WALL) {
            goTo(x, LANE_FAR_Y);  // (also on Auto6's cross to the far wall, when SQUARE sends it there first)
        }
        super.pressWall(which, x);
    }

    /** Pressed on that wall now (odometry within WALL_SHORT of it)? Not after a trip that something blocked. */
    boolean onWall(int which) {
        return Math.abs(posY - (which == FAR ? 144 - ROBOT_HALF : ROBOT_HALF)) <= WALL_SHORT;
    }

    /**
     * After a trip to a shooting wall: if it is not on that wall (something blocked the way, the planner
     * found none), it must not shoot from where it stands (simulator: a robot parked in our lane, and the
     * volley went at a CELL that was down). It shoots nothing more and parks if it can.
     */
    void checkArrived(int which) {
        if (!onWall(which)) {
            stopShooting = true;
            note(String.format(Locale.US, "did NOT get to the %s (odometry X %.0f Y %.0f): no volley from here, park if it can",
                    spotName(which), posX, posY));
        }
    }

    /**
     * The pods position the robot in turns on the spot too (PODS_IN_TURNS). With the Pinpoint in use,
     * Auto6's updateOdometry reads "turning" for two things: take the position from the wheels, and skip
     * the pod checks (in a turn the pods roll on their offsets, which says nothing about them). So while
     * it turns, "turning" is cleared for that one call and "pressing" (which also skips the pod checks) is
     * set instead. (Its third use, the wheel-slip check of the wheel heading, only runs on the wheels.)
     */
    @Override
    void updateOdometry() {
        if (!PODS_IN_TURNS || !turning || !usePinpoint || pinpoint == null || pinpointOff) {
            super.updateOdometry();
            return;
        }
        boolean wasPressing = pressing;
        turning = false;
        pressing = true;
        try {
            super.updateOdometry();
        } finally {
            turning = true;
            pressing = wasPressing;
        }
    }

    // ================================================================ INIT SCREEN

    List<PlanStep> plan10;
    int plan10Key = -1;

    /** Auto6's INIT screen without the camera lines, with Auto10's plan. */
    @Override
    void showInit() {
        String alliance = blue ? "BLUE" : "RED";
        int up = startUp();
        if (plan10 == null || plan10Key != startSpot * 10 + up) {  // planning the routes takes a moment: once per pick
            plan10 = planFor10(startSpot, up);
            plan10Key = startSpot * 10 + up;
            previewClock.reset();
        }
        List<PlanStep> plan = plan10;
        double total = 0;
        for (PlanStep s : plan) {
            total += s.seconds;
        }
        double loop = total / PREVIEW_SPEED + PREVIEW_PAUSE;
        double previewAt = Math.min(total, (previewClock.seconds() % loop) * PREVIEW_SPEED);
        double[] preview = planPose(plan, spotPose(startSpot)[0], spotPose(startSpot)[1], previewAt);
        boolean pin = usePinpoint && pinpoint != null && !pinpointOff;
        telemetry.addLine("######## " + title() + " + " + (pin ? "PINPOINT" : "WHEEL ENCODERS") + " ########");
        telemetry.addLine(String.format(">> %s  |  %s %s  |  %s <<", alliance, spotName(startSpot), tile(blue, startSpot), upName(up)));
        showMap(plan, up, preview);
        telemetry.addLine(String.format(Locale.US, "@ preview of the plan: %4.1f s of %.1f   now: %s",
                previewAt, total, planWord(plan.get((int) preview[2]).word)));
        telemetry.addLine("   CIRCLE red / TRIANGLE blue");
        telemetry.addLine("   DPAD up or down start: " + (startAtAudience ? "[AUDIENCE WALL]  opposite wall" : " audience wall  [OPPOSITE WALL]"));
        telemetry.addLine("   CROSS (X) position by: " + (usePinpoint ? " wheel encoders  [PINPOINT]" : "[WHEEL ENCODERS]  pinpoint")
                + (usePinpoint && pinpoint == null ? "   (NO pinpoint in the configuration: wheel encoders)" : ""));
        telemetry.addLine("   SQUARE up CELL at START: " + (squarePick == 0 ? "[NORMAL] audience  opposite" : squarePick == 1
                ? " normal [AUDIENCE] opposite" : " normal  audience [OPPOSITE]") + "   (normal = the CELL at your GARDEN's wall)");
        telemetry.addLine("CHECK: robot on tile " + tile(blue, startSpot) + ", front FLAT on " + wallName(blue, startSpot)
                + ", back to the " + alliance + " HIVE");
        telemetry.addLine("       launcher pointing at the CELL: the first shots go from exactly here, no aiming");
        StringBuilder words = new StringBuilder();
        for (int i = 0; i < plan.size(); i++) {
            String word = planWord(plan.get(i).word);
            words.append(i > 0 ? " > " : "").append(i == (int) preview[2] ? "[" + word + "]" : word);
        }
        telemetry.addLine(String.format(Locale.US, "PLAN: %s (about %.1f s)", words, total));
        telemetry.addLine("NO CAMERA: every volley is taken as tipping the HIVE, so the next one goes from the other wall");
        telemetry.addLine(pin ? "ODOMETRY: PINPOINT the whole run (drives, walls, volleys" + (PODS_IN_TURNS ? ", turns" : "") + ")"
                : "ODOMETRY: WHEEL ENCODERS (press CROSS for the PINPOINT)");
        telemetry.addData("Odometry", odometryLine());
        if (pinpoint != null) {
            // Push the robot by hand in INIT to check the pods (as in Pinpoint Test): forward = X up, to its left = Y up.
            telemetry.addData("Pods", "X %d  Y %d (push it forward: X goes up; to its left: Y goes up)",
                    pinpoint.getEncoderX() * (X_POD_DIRECTION == GoBildaPinpointDriver.EncoderDirection.REVERSED ? -1 : 1),
                    pinpoint.getEncoderY() * (Y_POD_DIRECTION == GoBildaPinpointDriver.EncoderDirection.REVERSED ? -1 : 1));
        }
        telemetry.addData("Turret", turretNote);
        if (!imuNote.isEmpty()) {
            telemetry.addData("IMU", imuNote);
        }
        telemetry.addData("Heading", "%+5.1f deg (start %.0f)   hub tilt %+.0f %+.0f (flat floor: 0 0)", wrapDegrees(heading),
                spotPose(startSpot)[2], hubPitch, hubRoll);
        telemetry.update();
    }
}
