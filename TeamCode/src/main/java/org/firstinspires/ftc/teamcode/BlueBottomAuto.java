package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE, bottom wall, column D (partner side): leave + park (no shot from this wall). All the logic is in ShootParkAuto. */
@Autonomous(name = "Auto BLUE Bottom", group = "Match", preselectTeleOp = "TeleOp BLUE")
public class BlueBottomAuto extends ShootParkAuto {
    @Override protected ShootParkPaths route() { return new BlueBottomPaths(); }
    @Override protected String label() { return "AUTO BLUE BOTTOM"; }
}
