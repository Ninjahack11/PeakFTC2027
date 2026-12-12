package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE, top wall, column D (garden side). Route: BlueTopGardenPaths. All the logic is in GardenAuto. */
@Autonomous(name = "Auto BLUE Top Garden", group = "Match", preselectTeleOp = "TeleOp BLUE")
public class BlueTopGardenAuto extends GardenAuto {
    @Override protected GardenPaths route() { return new BlueTopGardenPaths(); }
    @Override protected boolean blue() { return true; }
    @Override protected String label() { return "AUTO BLUE TOP GARDEN"; }
}
