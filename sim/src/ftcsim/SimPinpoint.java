package ftcsim;

import java.util.Random;

/**
 * The goBILDA Pinpoint odometry computer: two free-rolling odometry pods on the robot's TRUE body and
 * the Pinpoint's own IMU, integrated at every physics step (the real one runs about 1500 times a second).
 *
 * The pods roll with the floor, so unlike the mecanum wheels they don't slip: pushing a wall or a HIVE
 * leg, they stand still. What can still be wrong, from the scenario:
 *   podXOff / podYOff    the TRUE pod offsets (mm) when the code's are different (code: 0, not measured):
 *                        every turn then moves the Pinpoint's position by (true - code) x angle
 *   podScale             wrong POD_KIND: the Pinpoint's inches are this many true inches
 *   podFlipX / podFlipY  a pod counts the wrong way;   podDeadX / podDeadY  a pod counts nothing
 *   podNoise, pinImuDrift, pinImuScale                 small errors of a good one
 *   pinFailAt / pinFailLen / pinFailKind               it stops answering (status != READY)
 *   pinJumpAt / pinJumpIn                              one reading far off (a bad I2C read)
 * The Pinpoint's own frame starts at 0, 0, 0 where resetPosAndIMU() was called: x = the robot's forward
 * then, y = its left, heading counter-clockwise, as on the real one.
 */
public class SimPinpoint {
    private static final double MM_PER_IN = 25.4;
    private final SimContext ctx;
    private final Scenario s;
    private final World w;
    private final Random rng;

    // what the code told it
    private double codeXOffMm = 0, codeYOffMm = 0;
    private boolean codeFourBar = true, codeFlipX = false, codeFlipY = false;
    // its state (its own frame): mm, mm, radians; pod counts
    private double px, py, ph, imuH;
    private double ticksX, ticksY;
    private double calUntil = -1;
    private boolean everReset = false;
    // the TRUE robot at the last step
    private double lastX, lastY, lastH;
    private boolean jumped = false;

    public SimPinpoint(SimContext ctx) {
        this.ctx = ctx;
        this.s = ctx.scenario;
        this.w = ctx.world;
        this.rng = new Random(s.seed * 2654435761L + 17);
    }

    public void setOffsets(double xMm, double yMm) {
        codeXOffMm = xMm;
        codeYOffMm = yMm;
    }

    public void setPodKind(boolean fourBar) {
        codeFourBar = fourBar;
    }

    public void setDirections(boolean xReversed, boolean yReversed) {
        codeFlipX = xReversed;
        codeFlipY = yReversed;
    }

    /** resetPosAndIMU: position 0, heading 0, and the IMU calibrates for a moment. */
    public void reset() {
        px = py = ph = imuH = 0;
        calUntil = ctx.now() + s.pinCalTime;
        everReset = true;
        lastX = w.x;
        lastY = w.y;
        lastH = w.hDeg;
    }

    /** One physics step: the pods and its IMU follow the TRUE robot. */
    void step(double dt) {
        if (!everReset) {
            lastX = w.x;
            lastY = w.y;
            lastH = w.hDeg;
            return;
        }
        double dx = w.x - lastX, dy = w.y - lastY, dTh = Math.toRadians(w.hDeg - lastH);
        double mid = Math.toRadians(lastH) + dTh / 2;
        lastX = w.x;
        lastY = w.y;
        lastH = w.hDeg;
        if (ctx.now() < calUntil) {
            return;  // calibrating: it doesn't count yet
        }
        // the robot's middle moved this much forward / to its left (inches), and turned dTh
        double fwd = dx * Math.cos(mid) + dy * Math.sin(mid);
        double left = -dx * Math.sin(mid) + dy * Math.cos(mid);
        // what each pod really rolled: the forward pod sits podXOff to the left, the sideways pod podYOff in front
        double podX = fwd - dTh * s.podXOff / MM_PER_IN;
        double podY = left + dTh * s.podYOff / MM_PER_IN;
        podX *= 1 + s.podNoise * rng.nextGaussian();
        podY *= 1 + s.podNoise * rng.nextGaussian();
        if (s.podDeadX) podX = 0;
        if (s.podDeadY) podY = 0;
        // A pod reads the right way when the code's direction matches how it is mounted (setEncoderDirections);
        // podFlip turns it wrong on top of that.
        if (s.podFlipX ^ (s.podMountBackX != codeFlipX)) podX = -podX;
        if (s.podFlipY ^ (s.podMountBackY != codeFlipY)) podY = -podY;
        // counts (4-bar pods: 19.894 counts / mm; swingarm 13.263); the Pinpoint turns them back into inches with ITS pod kind
        double trueCountsPerMm = 19.89436789, codeCountsPerMm = codeFourBar ? 19.89436789 : 13.26291192;
        // The raw counters ignore the code's direction (as on the real Pinpoint): only the position uses it.
        ticksX += podX * MM_PER_IN * trueCountsPerMm * (codeFlipX ? -1 : 1);
        ticksY += podY * MM_PER_IN * trueCountsPerMm * (codeFlipY ? -1 : 1);
        double scale = trueCountsPerMm / codeCountsPerMm / s.podScale;
        double mX = podX * scale, mY = podY * scale;  // the pods as the Pinpoint reads them, inches
        // its IMU
        double dImu = dTh * (1 + s.pinImuScale) + Math.toRadians(s.pinImuDrift) * dt;
        double hMid = imuH + dImu / 2;
        imuH += dImu;
        // its odometry: pods back to the middle with the CODE's offsets, then into its own frame
        double f = mX + dImu * codeXOffMm / MM_PER_IN;
        double l = mY - dImu * codeYOffMm / MM_PER_IN;
        px += (f * Math.cos(hMid) - l * Math.sin(hMid)) * MM_PER_IN;
        py += (f * Math.sin(hMid) + l * Math.cos(hMid)) * MM_PER_IN;
        ph = imuH;
    }

    /** One update(): x mm, y mm, heading rad, encoder X, encoder Y, status (DeviceStatus index), readings a second. */
    public double[] read() {
        double mt = ctx.matchTime();
        int status = 1;  // READY
        if (!everReset) status = 0;  // NOT_READY
        else if (ctx.now() < calUntil) status = 2;  // CALIBRATING
        if (s.pinFailAt >= 0 && ctx.isStarted() && mt >= s.pinFailAt && mt < s.pinFailAt + s.pinFailLen) {
            status = com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus.valueOf(s.pinFailKind).ordinal();
        }
        double x = px, y = py;
        if (s.pinJumpAt >= 0 && ctx.isStarted() && mt >= s.pinJumpAt && !jumped) {
            jumped = true;
            x += s.pinJumpIn * MM_PER_IN;  // one garbage reading
            ctx.event(String.format(java.util.Locale.US, "Pinpoint: one reading %.0f in. off (scenario)", s.pinJumpIn));
        }
        return new double[] {x, y, ph, Math.round(ticksX), Math.round(ticksY), status, 1500 + rng.nextGaussian() * 20};
    }
}
