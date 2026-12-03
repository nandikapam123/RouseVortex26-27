package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class ourPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(13.13, 132.31, 0);
    private final Pose path1 = poseFactory.of(12.91, 115.09, 0);
   // private final Pose path1Control1 = poseFactory.of(24.1765, 19.5326, 0);

    public Pose getStartPose() {
        return start;
    }

    public Path path1() {
        //return Paths.curve(start, path1Control1, path1).linear(start, path1);
        return Paths.line(start, path1).constant(start);
    }
}