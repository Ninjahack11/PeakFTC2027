package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Red_Bottom_Garden.pp.json: Blue Top Garden turned half a turn about the field centre. Field inches, degrees. */
public class RedBottomGardenPaths implements GardenPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose redBottomGarden = poseFactory.of(58.96, 9, 90);
    public final Pose pulloffthewall = poseFactory.of(58.96, 20, 90);
    private final Pose turntowardthegardenStart = poseFactory.of(58.96, 20, 90);
    public final Pose turntowardthegarden = poseFactory.of(36.96, 20, 180);
    // Dec 13: 3 in off BOTH walls (mirror of blue's 129.5; was 9.5, 9.5 = 0.5 in). Never touch the wall.
    public final Pose intakegardenpollendriveintothecorner = poseFactory.of(12, 12, 180);
    public final Pose backawayfromthewall = poseFactory.of(31.5, 20, 180);
    private final Pose backtotheshootingspotStart = poseFactory.of(31.5, 20, 180);
    public final Pose backtotheshootingspot = poseFactory.of(58.96, 26.5, 90);   // closer, robust shot (mirror of blue y 115)
    // Dec 13 (team: don't park on the wall): 6 in off the red wall (was x 10 = 1 in); still ~5 in inside the LOADING ZONE
    public final Pose parkloadingzoneendnearertheHIVE = poseFactory.of(15, 90.5, 90);
    private final Pose parkControl1 = poseFactory.of(23.5, 31.5, 0);
    private final Pose parkControl2 = poseFactory.of(21.5, 69.5, 0);

    public Pose start() { return redBottomGarden; }
    public Pose pullOffPose() { return pulloffthewall; }
    public Pose gardenTurnPose() { return turntowardthegarden; }
    public Pose cornerPose() { return intakegardenpollendriveintothecorner; }
    public Pose backAwayPose() { return backawayfromthewall; }
    public Pose shootPose() { return backtotheshootingspot; }
    public Pose parkPose() { return parkloadingzoneendnearertheHIVE; }

    public Path pulloffthewall() {
        return Paths.line(redBottomGarden, pulloffthewall).constant(pulloffthewall);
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
        return Paths.curve(backtotheshootingspot, parkControl1, parkControl2, parkloadingzoneendnearertheHIVE).constant(parkloadingzoneendnearertheHIVE);
    }

    public Path parkFrom(Pose from) {
        return Paths.curve(from, parkControl1, parkControl2, parkloadingzoneendnearertheHIVE).constant(parkloadingzoneendnearertheHIVE);
    }
}
