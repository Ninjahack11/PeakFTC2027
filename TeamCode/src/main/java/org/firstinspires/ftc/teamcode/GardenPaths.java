package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** One garden-side auto route: shoot from the wall, pull off, collect the garden, shoot again, park. */
interface GardenPaths {
    Pose start();
    Pose pullOffPose();
    Pose gardenTurnPose();
    Pose cornerPose();
    Pose backAwayPose();
    Pose shootPose();
    Pose parkPose();

    Path pulloffthewall();
    Path turntowardthegarden();
    Path intakegardenpollendriveintothecorner();
    Path backawayfromthewall();
    Path backtotheshootingspot();
    Path parkloadingzoneendnearertheHIVE();
    /** Same park curve (same control points), starting from wherever the auto shot from. */
    Path parkFrom(Pose from);
}
