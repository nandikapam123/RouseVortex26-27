package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * Drives one curve from (72, 10) to (10, 108) (ourPaths.path1). Nothing else moves.
 *
 * The turret is not used. The ball blocker starts closed.
 * The end pose is handed to the driver TeleOp so field-centric drive knows where the robot is.
 */
@Autonomous(name = "Auton")
public class Auton extends OpMode {
    private final ourPaths paths = new ourPaths();
    private Follower follower;
    private Shooter shooter;
    private boolean started;

    @Override
    public void init() {
        Scheduler.reset();
        storePose.autonomousEndPose = null;
        shooter = new Shooter(hardwareMap); // flywheel off, blocker closed
        follower = Constants.create(hardwareMap);
        follower.setPose(paths.getStartPose());
        follower.update();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Ready. Press START to drive the path.");
        telemetry.update();
    }

    @Override
    public void start() {
        started = true;
        waitMs(150000);
        schedule(follow(follower, paths.path1()));
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stop();

        if (started && follower != null) {
            Pose end = follower.pose();
            if (end != null && Double.isFinite(end.x()) && Double.isFinite(end.y())
                    && Double.isFinite(end.heading())) {
                storePose.autonomousEndPose = end;
            }
        }
    }
}