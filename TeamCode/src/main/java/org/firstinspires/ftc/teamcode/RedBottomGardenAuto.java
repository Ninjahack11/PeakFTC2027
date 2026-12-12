package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED, bottom wall, column C (garden side). Route: RedBottomGardenPaths. All the logic is in GardenAuto. */
@Autonomous(name = "Auto RED Bottom Garden", group = "Match", preselectTeleOp = "TeleOp RED")
public class RedBottomGardenAuto extends GardenAuto {
    @Override protected GardenPaths route() { return new RedBottomGardenPaths(); }
    @Override protected boolean blue() { return false; }
    @Override protected String label() { return "AUTO RED BOTTOM GARDEN"; }
}
