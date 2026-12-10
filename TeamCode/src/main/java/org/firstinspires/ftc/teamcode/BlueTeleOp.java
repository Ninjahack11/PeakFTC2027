package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** BLUE alliance: turret tracks HIVE tags 38-45. All the code is in MainTeleOp.java. */
@TeleOp(name = "TeleOp BLUE", group = "Match")
public class BlueTeleOp extends MainTeleOp {
    @Override
    protected boolean isRedAlliance() { return false; }
}
