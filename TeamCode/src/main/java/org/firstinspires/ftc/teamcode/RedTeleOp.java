package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** RED alliance: turret tracks HIVE tags 30-37. All the code is in MainTeleOp.java. */
@TeleOp(name = "TeleOp RED", group = "Match")
public class RedTeleOp extends MainTeleOp {
    @Override
    protected boolean isRedAlliance() { return true; }
}
