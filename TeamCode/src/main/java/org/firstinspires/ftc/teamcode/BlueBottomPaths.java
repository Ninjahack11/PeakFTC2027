package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Blue_Bottom.pp.json: bottom wall, column D; parks at the wall end of the BLUE loading zone. Field inches, degrees. */
public class BlueBottomPaths implements ShootParkPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose startPose = poseFactory.of(82.54, 9, 90);
    public final Pose pulloffthewall = poseFactory.of(82.54, 20, 90);
    public final Pose parkPose = poseFactory.of(131.5, 21, 90);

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
