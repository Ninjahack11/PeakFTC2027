package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** BLUE alliance match TeleOp: field position from odometry + every HIVE tag, aims at the BLUE HIVE's up cell. Code in MatchTeleOp.java. */
@TeleOp(name = "Match BLUE", group = "Match")
public class MatchBlueTeleOp extends MatchTeleOp {
    @Override
    protected boolean isRedAlliance() { return false; }
}
