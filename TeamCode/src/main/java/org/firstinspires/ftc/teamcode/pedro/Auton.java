package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.HiveTargets.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.RobotState;

import org.firstinspires.ftc.teamcode.pedro.Paths.Route;

public abstract class Auton extends OpMode {
    private static final double START_WAIT_SECONDS = 10;
    private static final String GROUP = "Vortex Auto";

    private final Route route;
    private final Alliance alliance;
    private final ElapsedTime startTimer = new ElapsedTime();
    private Follower follower;
    private GoBildaPinpointDriver pinpoint;
    private AutoScoring scoring;
    private Path path;
    private boolean started;
    private boolean pathStarted;
    private boolean aborted;

    Auton(Alliance alliance, Route route) {
        this.alliance = alliance;
        this.route = route;
    }

    @Override
    public final void init() {
        storePose.autonomousEndPose = null;
        RobotState.alliance = alliance;
        follower = Constants.create(hardwareMap);
        pinpoint = Constants.getPinpoint(hardwareMap);
        follower.setPose(route.startPose(alliance));
        path = route.build(alliance);
        if (route == Route.SHOOT_THEN_DRIVE) {
            scoring = new AutoScoring(hardwareMap);
        }
    }

    @Override
    public final void init_loop() {
        follower.update();
        telemetry.addData("Selected", "%s %s", alliance, route);
        Pose start = route.startPose(alliance);
        telemetry.addData("Place robot at", "X %.2f / Y %.2f / Heading %.0f deg",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.addData("Pinpoint", Constants.hasValidPose(pinpoint, follower.pose()) ? "Ready" : "Unavailable");
        if (scoring != null) {
            telemetry.addLine("Secure the launcher pointing straight ahead.");
            scoring.showStatus(telemetry);
        }
        telemetry.update();
    }

    @Override
    public final void start() {
        startTimer.reset();
        started = true;
    }

    @Override
    public final void loop() {
        follower.update();
        Pose pose = follower.pose();
        if (!Constants.hasValidPose(pinpoint, pose)) {
            aborted = true;
            stopOutputs();
        }
        double elapsed = startTimer.seconds();
        double delay = route == Route.PATH_3 || route == Route.PATH_4 ? 0 : START_WAIT_SECONDS;
        if (aborted) {
            telemetry.addLine("Autonomous stopped: Pinpoint pose unavailable.");
        } else if (elapsed < delay) {
            if (scoring != null) scoring.update(elapsed, telemetry);
            telemetry.addData("Drive starts in", "%.1f s", delay - elapsed);
        } else if (!pathStarted) {
            if (scoring != null) scoring.stop();
            follower.follow(path);
            pathStarted = true;
        } else {
            telemetry.addData("Follower", follower.mode());
        }
        if (pose != null) {
            telemetry.addData("Pose", "X %.2f / Y %.2f / Heading %.0f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        }
        telemetry.update();
    }

    @Override
    public final void stop() {
        if (started && !aborted && follower != null && Constants.hasValidPose(pinpoint, follower.pose())) {
            storePose.autonomousEndPose = follower.pose();
        }
        stopOutputs();
    }

    private void stopOutputs() {
        if (scoring != null) scoring.stop();
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
    }

    @Autonomous(name = "Red 1 - Shoot Then Drive", group = GROUP)
    public static final class Red1 extends Auton {
        public Red1() { super(Alliance.RED, Route.SHOOT_THEN_DRIVE); }
    }

    @Autonomous(name = "Red 2 - Wait Then Drive", group = GROUP)
    public static final class Red2 extends Auton {
        public Red2() { super(Alliance.RED, Route.WAIT_THEN_DRIVE); }
    }

    @Autonomous(name = "Red 3 - Drive Now", group = GROUP)
    public static final class Red3 extends Auton {
        public Red3() { super(Alliance.RED, Route.PATH_3); }
    }

    @Autonomous(name = "Red 4 - Drive Now", group = GROUP)
    public static final class Red4 extends Auton {
        public Red4() { super(Alliance.RED, Route.PATH_4); }
    }

    @Autonomous(name = "Blue 1 - Shoot Then Drive", group = GROUP)
    public static final class Blue1 extends Auton {
        public Blue1() { super(Alliance.BLUE, Route.SHOOT_THEN_DRIVE); }
    }

    @Autonomous(name = "Blue 2 - Wait Then Drive", group = GROUP)
    public static final class Blue2 extends Auton {
        public Blue2() { super(Alliance.BLUE, Route.WAIT_THEN_DRIVE); }
    }

    @Autonomous(name = "Blue 3 - Drive Now", group = GROUP)
    public static final class Blue3 extends Auton {
        public Blue3() { super(Alliance.BLUE, Route.PATH_3); }
    }

    @Autonomous(name = "Blue 4 - Drive Now", group = GROUP)
    public static final class Blue4 extends Auton {
        public Blue4() { super(Alliance.BLUE, Route.PATH_4); }
    }
}
