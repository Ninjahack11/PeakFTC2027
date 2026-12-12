package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE alliance auto. All the code and the spots to measure are in MainAuto.java. */
@Autonomous(name = "Auto BLUE", group = "Match", preselectTeleOp = "TeleOp BLUE")
public class BlueAuto extends MainAuto {
    @Override
    protected boolean isRedAlliance() { return false; }
}
