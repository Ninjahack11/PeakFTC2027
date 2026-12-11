package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Where the robot is: Pinpoint odometry, or the Control Hub's IMU if the Pinpoint stops working.
 * On the IMU the turret still follows the robot TURNING, but driving is not measured (the camera can still correct it).
 */
class RobotPose {
    // !!! SET to how the Control Hub is mounted, or the IMU backup will turn the wrong way.
    static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    boolean ok = false;
    double x = 0, y = 0, heading = 0, turnRateDeg = 0;
    String source = "NONE";

    private IMU imu;
    private boolean everOdo = false, wasLost = false, haveYaw = false;
    private double imuOffset = 0, lastYawMs = -1e9;
    private double rawX, rawY, rawH;                 // last good Pinpoint reading
    private double baseX = 0, baseY = 0, baseH = 0;  // only used if the Pinpoint restarts from zero mid-match

    RobotPose(HardwareMap map) {
        try {
            imu = map.get(IMU.class, "imu");
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        } catch (Exception e) {
            imu = null;
        }
    }

    boolean hasImu() { return imu != null; }

    void update(boolean odoOk, double px, double py, double h, double rateDeg) {
        double now = System.nanoTime() / 1e6;
        if (odoOk && !Double.isNaN(px + py + h + rateDeg)) {
            // Came back reading zero when it wasn't at zero before = it rebooted. Carry on from where we were.
            if (wasLost && everOdo && Math.hypot(px, py) < 50 && Math.abs(h) < Math.toRadians(5)
                    && (Math.hypot(rawX, rawY) > 150 || Math.abs(rawH) > Math.toRadians(15))) {
                baseH = heading - h;
                baseX = x - (px * Math.cos(baseH) - py * Math.sin(baseH));
                baseY = y - (px * Math.sin(baseH) + py * Math.cos(baseH));
            }
            wasLost = false;
            everOdo = true;
            rawX = px; rawY = py; rawH = h;
            x = baseX + px * Math.cos(baseH) - py * Math.sin(baseH);
            y = baseY + px * Math.sin(baseH) + py * Math.cos(baseH);
            heading = h + baseH;
            turnRateDeg = rateDeg;
            ok = true;
            source = "PINPOINT";
            if (imu != null && now - lastYawMs > 250 && Math.abs(rateDeg) < 30) {   // keep the backup lined up
                try {
                    imuOffset = heading - imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
                    haveYaw = true;
                } catch (Exception e) {
                    imu = null;
                }
                lastYawMs = now;
            }
            return;
        }
        wasLost = true;
        ok = false;
        source = "NONE";
        turnRateDeg = 0;
        if (imu == null) return;
        try {
            double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            if (!haveYaw) { imuOffset = heading - yaw; haveYaw = true; }
            heading = yaw + imuOffset;
            turnRateDeg = imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;
            ok = true;
            source = "IMU (turning only)";
        } catch (Exception e) {
            imu = null;
        }
    }
}
