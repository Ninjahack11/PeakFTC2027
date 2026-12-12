package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Red_Top.pp.json: top wall, column C; parks at the wall end of the RED loading zone. Field inches, degrees. */
public class RedTopPaths implements ShootParkPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose startPose = poseFactory.of(58.96, 132.5, 270);
    public final Pose pulloffthewall = poseFactory.of(58.96, 121.5, 270);
    public final Pose parkPose = poseFactory.of(10, 120.5, 270);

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
