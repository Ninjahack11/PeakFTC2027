package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** One non-garden auto route: shoot from the wall, pull off, park. */
interface ShootParkPaths {
    Pose start();
    Pose pullOffPose();
    Pose parkPose();

    Path pulloffthewall();
    Path park();
}
