package com.qualcomm.hardware.gobilda;

import com.qualcomm.robotcore.hardware.HardwareDevice;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import ftcsim.SimContext;
import ftcsim.SimPinpoint;

/**
 * SIMULATOR stand-in for the FTC SDK's goBILDA Pinpoint driver (the calls Auto6 and PinpointTest use).
 * The odometry itself is ftcsim.SimPinpoint: two pods on the robot's TRUE body and the Pinpoint's own
 * IMU, integrated every physics step, as the real one does about 1500 times a second. update() is one
 * I2C read (it costs Control Hub time) and copies the newest numbers, like the real driver.
 */
public class GoBildaPinpointDriver implements HardwareDevice {

    public enum GoBildaOdometryPods { goBILDA_SWINGARM_POD, goBILDA_4_BAR_POD }

    public enum EncoderDirection { FORWARD, REVERSED }

    public enum DeviceStatus { NOT_READY, READY, CALIBRATING, FAULT_X_POD_NOT_DETECTED, FAULT_Y_POD_NOT_DETECTED, FAULT_NO_PODS_DETECTED,
        FAULT_IMU_RUNAWAY, FAULT_BAD_READ }

    private final SimPinpoint sim;
    private double x, y, h, freq;  // mm, mm, radians, as last read
    private int encX, encY;
    private DeviceStatus status = DeviceStatus.NOT_READY;

    /** Simulator: built by ftcsim.SimContext. */
    public GoBildaPinpointDriver(SimPinpoint sim) {
        this.sim = sim;
    }

    private void i2c(double seconds) {
        SimContext.get().tick(seconds);
    }

    public void update() {
        SimContext c = SimContext.get();
        i2c(c.scenario.costPinpointRead);
        double[] r = sim.read();  // x mm, y mm, heading rad, encX, encY, status index, frequency
        status = DeviceStatus.values()[(int) r[5]];
        if (status == DeviceStatus.FAULT_BAD_READ) {
            return;  // the real driver keeps the last good numbers
        }
        x = r[0];
        y = r[1];
        h = r[2];
        encX = (int) r[3];
        encY = (int) r[4];
        freq = r[6];
    }

    public void setOffsets(double xOffset, double yOffset, DistanceUnit unit) {
        i2c(0.001);
        sim.setOffsets(unit.toMm(xOffset), unit.toMm(yOffset));
    }

    public void setEncoderResolution(GoBildaOdometryPods pods) {
        i2c(0.001);
        sim.setPodKind(pods == GoBildaOdometryPods.goBILDA_4_BAR_POD);
    }

    public void setEncoderDirections(EncoderDirection xEncoder, EncoderDirection yEncoder) {
        i2c(0.001);
        sim.setDirections(xEncoder == EncoderDirection.REVERSED, yEncoder == EncoderDirection.REVERSED);
    }

    public void resetPosAndIMU() {
        i2c(0.001);
        sim.reset();
    }

    public void recalibrateIMU() {
        i2c(0.001);
        sim.reset();
    }

    public DeviceStatus getDeviceStatus() {
        return status;
    }

    public double getPosX(DistanceUnit unit) {
        return unit.fromUnit(DistanceUnit.MM, x);
    }

    public double getPosY(DistanceUnit unit) {
        return unit.fromUnit(DistanceUnit.MM, y);
    }

    public double getHeading(AngleUnit unit) {
        double a = Math.atan2(Math.sin(h), Math.cos(h));  // normalized, as the real driver
        return unit == AngleUnit.DEGREES ? Math.toDegrees(a) : a;
    }

    public double getFrequency() {
        return freq;
    }

    public int getEncoderX() {
        return encX;
    }

    public int getEncoderY() {
        return encY;
    }

    @Override
    public String getDeviceName() {
        return "goBILDA Pinpoint (simulated)";
    }
}
