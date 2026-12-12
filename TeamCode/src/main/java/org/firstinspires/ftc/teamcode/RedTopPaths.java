package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Red_Top.pp.json: top wall, column C; parks just over the line at the wall end of the RED loading zone. Field inches, degrees. */
public class RedTopPaths implements ShootParkPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose startPose = poseFactory.of(58.96, 132.5, 270);
    public final Pose pulloffthewall = poseFactory.of(58.96, 121.5, 270);
    // PARK just over the LOADING ZONE line (manual: "at least partially in", ~23 x 11 in, +-1 in), at the zone's
    // corner nearest our start wall so the garden robot has the HIVE end. red zone: x 0-11 (11 in deep), y ~94.5-117.5 (tile lines); robot corner ~5 in over both lines.
    // Was (10, 120.5, 270): deeper in the zone. More margin = move it further into the zone.
    public final Pose parkPose = poseFactory.of(15, 122, 270);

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
