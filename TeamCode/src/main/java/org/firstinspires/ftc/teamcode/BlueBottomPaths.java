package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Blue_Bottom.pp.json: bottom wall, column D; parks just over the line at the wall end of the BLUE loading zone. Field inches, degrees. */
public class BlueBottomPaths implements ShootParkPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose startPose = poseFactory.of(82.54, 9, 90);
    public final Pose pulloffthewall = poseFactory.of(82.54, 20, 90);
    // PARK just over the LOADING ZONE line (manual: "at least partially in", ~23 x 11 in, +-1 in), at the zone's
    // corner nearest our start wall so the garden robot has the HIVE end. blue zone: x 130.5-141.5 (11 in deep), y ~24-47 (tile lines); robot corner ~5 in over both lines.
    // Was (131.5, 21, 90): deeper in the zone. More margin = move it further into the zone.
    public final Pose parkPose = poseFactory.of(126.5, 19.5, 90);

    public Pose start() { return startPose; }
    public Pose pullOffPose() { return pulloffthewall; }
    public Pose parkPose() { return parkPose; }

    public Path pulloffthewall() {
        return Paths.line(startPose, pulloffthewall).constant(pulloffthewall);
    }

    public Path park() {
        return Paths.line(pulloffthewall, parkPose).constant(parkPose);
    }
}
