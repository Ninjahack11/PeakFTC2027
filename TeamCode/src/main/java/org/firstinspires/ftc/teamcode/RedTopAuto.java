package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED, top wall, column C (partner side): shoot, pull off, park. All the logic is in ShootParkAuto. */
@Autonomous(name = "Auto RED Top", group = "Match", preselectTeleOp = "TeleOp RED")
public class RedTopAuto extends ShootParkAuto {
    @Override protected ShootParkPaths route() { return new RedTopPaths(); }
    @Override protected String label() { return "AUTO RED TOP"; }
}
