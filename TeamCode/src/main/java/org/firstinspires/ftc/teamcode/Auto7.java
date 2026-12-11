package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * AUTO7 NO CAMERA (Jin, 2026-12-10: "a new auto mode that doesn't rely on camera and always assumes the
 * hive is not tilted").
 *
 * It is Auto6 with the camera left out. Everything else is Auto6's: the same INIT picks (CIRCLE red,
 * TRIANGLE blue, DPAD start wall, SQUARE which CELL is up, CROSS wheel encoders or Pinpoint), the same
 * lanes, the same settings at the top of Auto6.java, the same run log (auto6-log-N.csv).
 *
 * What is different:
 *   - The Limelight is never asked for. No look before a shot, no "no tag, no shot", no aim trim.
 *   - No tip check. After every volley the HIVE is taken as NOT tipped: the CELL it shot at is still the
 *     one that is up. So: shoot, collect the GARDEN, and shoot the SAME CELL again if the time allows.
 *   - It shoots only the CELL at the wall it starts on and never drives to the other wall to shoot
 *     (changed 2026-12-10). SQUARE does nothing here. Start on your GARDEN's wall: shoot, GARDEN,
 *     shoot again, park if the time allows. Start on the other wall: shoot, then park.
 *   - CROSS starts on PINPOINT (pods + hub IMU heading). Press it for the wheel encoders.
 *
 * If a volley really does tip the HIVE, the next volley goes at a CELL that is down. That is the price
 * of not looking.
 */
@Autonomous(name = "Auto7 No Camera", group = "Robot", preselectTeleOp = "TeleOp")
public class Auto7 extends Auto6 {
    @Override
    protected boolean noCamera() {
        return true;
    }

    @Override
    protected String title() {
        return "AUTO7 NO CAMERA";
    }

    /** Jin 2026-12-10: the Pinpoint is the default here (CROSS still switches to the wheel encoders). */
    @Override
    protected boolean pinpointFirst() {
        return true;
    }

    /** Jin 2026-12-10: "no need to go the other end to shoot". */
    @Override
    protected boolean staysHere() {
        return true;
    }
}
