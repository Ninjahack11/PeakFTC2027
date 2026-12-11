package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** RED alliance: turret tracks HIVE tags 34-37 (new Limelight + odometry tracking, TagTurretTracker.java). */
@TeleOp(name = "TeleOp RED", group = "Match")
public class RedTeleOp extends MainTeleOp {
    @Override
    protected boolean isRedAlliance() { return true; }

    /** Set to false to go back to the original tracking. */
    @Override
    protected boolean useNewTracking() { return true; }
}
