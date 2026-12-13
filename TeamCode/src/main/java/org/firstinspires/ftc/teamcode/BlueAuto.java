package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/**
 * OLD BLUE alliance auto (MainAuto: its own old shooter, fixed 1800 RPM, unmeasured start-relative spots).
 * Hidden from the Driver Station (Dec 13): every auto in the list now uses the shared TrackingShooter (new tracking +
 * shooting). Its route is "Auto BLUE Top Garden". Delete the @Disabled line to bring it back.
 */
@Disabled
@Autonomous(name = "Auto BLUE", group = "Match", preselectTeleOp = "TeleOp BLUE")
public class BlueAuto extends MainAuto {
    @Override
    protected boolean isRedAlliance() { return false; }
}
