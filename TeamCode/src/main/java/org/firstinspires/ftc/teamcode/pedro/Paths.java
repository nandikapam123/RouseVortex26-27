package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.subsystems.HiveTargets;
import org.firstinspires.ftc.teamcode.subsystems.HiveTargets.Alliance;

final class Paths {
    private static final PoseFactory DEGREES = PoseFactory.degrees();

    enum Route {
        SHOOT_THEN_DRIVE(DEGREES.of(48, 9, 90),
                DEGREES.of(9.9753, 96.0229, 0), DEGREES.of(22.8804, 21, 45)),
        WAIT_THEN_DRIVE(DEGREES.of(21.8785, 132.5365, 270),
                DEGREES.of(13.6736, 118.1184, 0), DEGREES.of(22.1081, 118.737, 310)),
        PATH_3(DEGREES.of(10.9452, 71.7473, 90), DEGREES.of(10.2397, 95.5266, 90)),
        // Path 4: straight from (9, 132) to (9, 95), facing 90 deg the whole way.
        PATH_4(DEGREES.of(9, 132, 90), DEGREES.of(9, 95, 90));


        private final Pose start;
        private final Pose end;
        private final Pose intermediate;

        Route(Pose start, Pose end) {
            this(start, end, null);
        }

        Route(Pose start, Pose end, Pose intermediate) {
            this.start = start;
            this.end = end;
            this.intermediate = intermediate;
        }

        Pose startPose(Alliance alliance) {
            return forAlliance(start, alliance);
        }

        /** Start -> second pose (the middle point). Only for routes that have one. */
        Path buildFirstLeg(Alliance alliance) {
            Pose from = startPose(alliance);
            Pose middle = forAlliance(intermediate, alliance);
            return com.pedropathing.api.Paths.line(from, middle).linear(from, middle);
        }

        /** Second pose (the middle point) -> end. Only for routes that have one. */
        Path buildSecondLeg(Alliance alliance) {
            Pose middle = forAlliance(intermediate, alliance);
            Pose to = forAlliance(end, alliance);
            return com.pedropathing.api.Paths.line(middle, to).linear(middle, to);
        }

        Path build(Alliance alliance) {
            Pose from = startPose(alliance);
            Pose to = forAlliance(end, alliance);
            if (intermediate == null) {
                return com.pedropathing.api.Paths.line(from, to).constant(to);
            }
            Pose middle = forAlliance(intermediate, alliance);
            Path first = com.pedropathing.api.Paths.line(from, middle).linear(from, middle);
            Path second = com.pedropathing.api.Paths.line(middle, to).linear(middle, to);
            return com.pedropathing.api.Paths.path(first, second);
        }
    }

    private static Pose forAlliance(Pose pose, Alliance alliance) {
        if (alliance == Alliance.RED) return pose;
        double x = pose.x();
        double y = pose.y();
        double heading = pose.heading();
        double size = HiveTargets.FIELD_SIZE;
        switch (HiveTargets.BLUE_MIRROR) {
            case ACROSS_X_CENTER:
                return new Pose(size - x, y, Math.PI - heading);
            case ACROSS_Y_CENTER:
                return new Pose(x, size - y, -heading);
            case ROTATE_180:
                return new Pose(size - x, size - y, heading + Math.PI);
            default:
                return pose;
        }
    }
}