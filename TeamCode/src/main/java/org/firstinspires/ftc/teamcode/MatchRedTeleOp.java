package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** RED alliance match TeleOp: field position from odometry + every HIVE tag, aims at the RED HIVE's up cell. Code in MatchTeleOp.java. */
@TeleOp(name = "Match RED", group = "Match")
public class MatchRedTeleOp extends MatchTeleOp {
    @Override
    protected boolean isRedAlliance() { return true; }
}
