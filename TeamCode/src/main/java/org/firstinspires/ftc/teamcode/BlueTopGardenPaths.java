package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Exported from the Pedro Pathing Visualizer (Blue_Top_Garden.pp.json).
 * Changes from the export: the shooting spot is y 115 (CellShot: robust +-79 RPM there vs +-24 at 121.5), and the class was called "Paths", which clashes with com.pedropathing.api.Paths
 * and does not compile, so it is now BlueTopGardenPaths. Field coordinates in inches, headings in degrees.
 */
public class BlueTopGardenPaths implements GardenPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose blueTopGarden = poseFactory.of(82.54, 132.5, 270);
    public final Pose pulloffthewall = poseFactory.of(82.54, 121.5, 270);
    private final Pose turntowardthegardenStart = poseFactory.of(82.54, 121.5, 270);
    public final Pose turntowardthegarden = poseFactory.of(104.54, 121.5, 360);
    public final Pose intakegardenpollendriveintothecorner = poseFactory.of(132, 132, 360);
    public final Pose backawayfromthewall = poseFactory.of(110, 121.5, 360);
    private final Pose backtotheshootingspotStart = poseFactory.of(110, 121.5, 360);
    public final Pose backtotheshootingspot = poseFactory.of(82.54, 115, 270);   // 6.5 in closer than the pull-off spot: robust shot
    public final Pose parkloadingzoneendnearertheHIVE = poseFactory.of(131.5, 51, 270);
    private final Pose parkloadingzoneendnearertheHIVEControl1 = poseFactory.of(118, 110, 0);
    private final Pose parkloadingzoneendnearertheHIVEControl2 = poseFactory.of(120, 72, 0);

    public Pose start() { return blueTopGarden; }
    public Pose pullOffPose() { return pulloffthewall; }
    public Pose gardenTurnPose() { return turntowardthegarden; }
    public Pose cornerPose() { return intakegardenpollendriveintothecorner; }
    public Pose backAwayPose() { return backawayfromthewall; }
    public Pose shootPose() { return backtotheshootingspot; }
    public Pose parkPose() { return parkloadingzoneendnearertheHIVE; }

    public Path pulloffthewall() {
        return Paths.line(blueTopGarden, pulloffthewall).constant(pulloffthewall);
    }

    public Path turntowardthegarden() {
        return Paths.line(turntowardthegardenStart, turntowardthegarden).linear(turntowardthegardenStart, turntowardthegarden);
    }

    public Path intakegardenpollendriveintothecorner() {
        return Paths.line(turntowardthegarden, intakegardenpollendriveintothecorner).constant(intakegardenpollendriveintothecorner);
    }

    public Path backawayfromthewall() {
        return Paths.line(intakegardenpollendriveintothecorner, backawayfromthewall).constant(backawayfromthewall);
    }

    public Path backtotheshootingspot() {
        return Paths.line(backtotheshootingspotStart, backtotheshootingspot).linear(backtotheshootingspotStart, backtotheshootingspot);
    }

    public Path parkloadingzoneendnearertheHIVE() {
        return Paths.curve(backtotheshootingspot, parkloadingzoneendnearertheHIVEControl1, parkloadingzoneendnearertheHIVEControl2, parkloadingzoneendnearertheHIVE).constant(parkloadingzoneendnearertheHIVE);
    }

    public Path parkFrom(Pose from) {
        return Paths.curve(from, parkloadingzoneendnearertheHIVEControl1, parkloadingzoneendnearertheHIVEControl2, parkloadingzoneendnearertheHIVE).constant(parkloadingzoneendnearertheHIVE);
    }
}
