package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.HiveTargets.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.RobotState;

import org.firstinspires.ftc.teamcode.pedro.Paths.Route;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

public abstract class Auton extends OpMode {
    private static final double START_WAIT_SECONDS = 10;   // "2 - Wait Then Drive" waits this long
    private static final double PATH_4_WAIT_SECONDS = 18;  // "4 - Wait 18s Then Drive" waits this long
    private static final int SHOOT_AT_SECOND_POSE_MS = 5000; // "1 - Shoot Then Drive": time spent shooting
    private static final String GROUP = "Vortex Auto";
    // Only give up if the Pinpoint is unusable this long in a row (one bad reading is ignored).
    private static final double BAD_POSE_ABORT_SECONDS = 0.5;

    private final Route route;
    private final Alliance alliance;
    private final ElapsedTime startTimer = new ElapsedTime();
    private final ElapsedTime badPoseTimer = new ElapsedTime();
    private boolean poseWasBad;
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
        Scheduler.reset();
        follower.setPose(route.startPose(alliance));
        path = route.build(alliance);
        if (route == Route.SHOOT_THEN_DRIVE) {
            scoring = new AutoScoring(hardwareMap);
        }
    }

    @Override
    public final void init_loop() {
        // The Pinpoint resets itself when it starts up and can throw away a pose set too early.
        // Keep setting the start pose until START so it always sticks.
        follower.setPose(route.startPose(alliance));
        follower.update();
        telemetry.addData("Selected", "%s %s", alliance, route);
        Pose start = route.startPose(alliance);
        telemetry.addData("Place robot at", "X %.2f / Y %.2f / Heading %.0f deg",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        Pose now = follower.pose();
        telemetry.addData("Robot reads", "X %.2f / Y %.2f / Heading %.0f deg",
                now.x(), now.y(), Math.toDegrees(now.heading()));
        telemetry.addData("Pinpoint", Constants.hasValidPose(pinpoint, now) ? "Ready" : "Unavailable");
        if (scoring != null) {
            telemetry.addLine("Secure the launcher pointing straight ahead.");
            scoring.showStatus(telemetry);
        }
        telemetry.update();
    }

    @Override
    public final void start() {
        follower.setPose(route.startPose(alliance)); // one last time, right before moving
        follower.update();
        startTimer.reset();
        poseWasBad = false;
        started = true;
    }

    @Override
    public final void loop() {
        follower.update();
        Pose pose = follower.pose();
        if (!Constants.hasValidPose(pinpoint, pose)) {
            if (!poseWasBad) badPoseTimer.reset();
            poseWasBad = true;
            if (!aborted && badPoseTimer.seconds() >= BAD_POSE_ABORT_SECONDS) {
                aborted = true;
                stopOutputs();
            }
        } else {
            poseWasBad = false;
        }
        double elapsed = startTimer.seconds();
        double delay = route == Route.WAIT_THEN_DRIVE ? START_WAIT_SECONDS
                : route == Route.PATH_4 ? PATH_4_WAIT_SECONDS : 0;
        if (aborted) {
            telemetry.addLine("Autonomous stopped: Pinpoint pose unavailable.");
        } else if (elapsed < delay) {
            telemetry.addData("Drive starts in", "%.1f s", delay - elapsed);
        } else if (!pathStarted) {
            // Don't start the path from a bad Pinpoint reading; wait for the next good one.
            if (!poseWasBad) {
                if (route == Route.SHOOT_THEN_DRIVE) {
                    schedule(shootAtSecondPose());
                } else {
                    follower.follow(path);
                }
                pathStarted = true;
            }
        } else {
            telemetry.addData("Follower", follower.mode());
        }
        if (!aborted && pathStarted) Scheduler.execute();
        if (scoring != null) scoring.showStatus(telemetry);
        if (pose != null && Double.isFinite(pose.x())) {
            telemetry.addData("Pose", "X %.2f / Y %.2f / Heading %.0f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        }
        telemetry.update();
    }

    /**
     * "1 - Shoot Then Drive": no wait and no shot at the start.
     * Flywheel spins up while driving to the second pose, then 5 s of shooting there
     * (blocker open + transfer full), then everything stops and it drives to the end.
     */
    private Command shootAtSecondPose() {
        return sequential(
                instant(scoring::spinUp),
                follow(follower, route.buildFirstLeg(alliance)),
                instant(() -> scoring.feed(true)),
                waitMs(SHOOT_AT_SECOND_POSE_MS),
                instant(scoring::stop),
                follow(follower, route.buildSecondLeg(alliance))
        );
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

    @Autonomous(name = "Red 4 - Wait 18s Then Drive", group = GROUP)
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

    @Autonomous(name = "Blue 4 - Wait 18s Then Drive", group = GROUP)
    public static final class Blue4 extends Auton {
        public Blue4() { super(Alliance.BLUE, Route.PATH_4); }
    }
}