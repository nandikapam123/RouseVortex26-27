package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Main driver TeleOp, two drivers. The turret auto-aims at the center of the alliance's Hive.
 *
 * INIT (Gamepad 1):
 *   Cross / A           turret calibration mark (or confirm the saved calibration)
 *   Square / X          clear the turret calibration and redo it
 *   D-pad left / right  alliance: red / blue
 *   Circle / B          confirm the robot is at the practice start pose (only if Auton didn't run)
 *
 * Gamepad 1 - DRIVER (drivetrain only), PlayStation / Xbox names:
 *   Left stick          drive (field-centric)
 *   Right stick X       turn
 *   L1 / LB             slow mode on/off (70% max speed, for parking)
 *   Share / Back        reset field-centric "forward" to the way the robot faces now
 *
 * Gamepad 2 - OPERATOR (intake and shooting):
 *   L2 / LT (hold)      intake
 *   Circle / B (hold)   reverse intake
 *   R2 / RT (hold)      SHOOT: opens the ball blocker and runs the transfer at full power
 *   Square / X          turret auto-aim on/off (toggle off and on if aim pauses at a limit)
 *   D-pad up / down     intake speed +0.05 / -0.05
 *
 * The flywheel runs at a fixed Shooter.FLYWHEEL_POWER (0.56) from START to the end.
 */
@TeleOp(name = "Driver TeleOp")
public class PlanetaryMotorTeleOp extends OpMode {
    // Flywheel ("pm") + gate ("blocker") live in Shooter; intake/transfer ("intake") lives in
    // Intake. Auton uses the same classes, so names and positions match.
    private static final double START_INTAKE_POWER = 0.8;
    private static final double INTAKE_STEP = 0.05;

    // ---------- Drive ----------
    private static final double SLOW_SPEED = 0.7;        // slow mode = 30% slower than max
    // Field heading the driver treats as "forward" on the stick. 0 deg = the way the robot
    // faces at the Auton / practice start pose, away from the alliance wall.
    private static final double DRIVER_FORWARD_HEADING = Math.toRadians(0);

    private Follower follower;
    private Shooter shooter;
    private Intake intake;
    private TurretController turret;

    private double driverForward = DRIVER_FORWARD_HEADING;
    private boolean slowMode = false;
    private double intakePower = START_INTAKE_POWER;

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap); // flywheel off, gate closed
        intake = new Intake(hardwareMap);   // intake off

        follower = Constants.create(hardwareMap);
        turret = new TurretController(hardwareMap);
        // Starts from Auton's end pose if Auton just ran, otherwise the practice start pose.
        turret.seedTeleOpPose(follower);
    }

    @Override
    public void init_loop() {
        // Gamepad 1: alliance (D-pad L/R), confirm practice pose (B), turret calibration (A, X redo).
        turret.teleOpInit(gamepad1, telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        turret.startTeleOp();
        driverForward = DRIVER_FORWARD_HEADING;
        slowMode = false;
        intakePower = START_INTAKE_POWER;
    }

    @Override
    public void loop() {
        // ===================== Gamepad 1: drivetrain =====================
        if (gamepad1.leftBumperWasPressed()) slowMode = !slowMode;
        if (gamepad1.backWasPressed()) driverForward = follower.pose().heading();

        double speed = slowMode ? SLOW_SPEED : 1.0;
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * speed,
                gamepad1.left_stick_x * speed,
                gamepad1.right_stick_x * speed,
                follower.pose().heading() - driverForward
        );
        follower.manual(powers);
        follower.update();

        // ===================== Gamepad 2: intake speed =====================
        if (gamepad2.dpadUpWasPressed()) intakePower += INTAKE_STEP;
        if (gamepad2.dpadDownWasPressed()) intakePower -= INTAKE_STEP;
        intakePower = Math.max(0, Math.min(1, intakePower));

        // ===================== Gamepad 2: shoot / intake / reverse =====================
        // Shoot wins over everything: blocker open + transfer at full power.
        boolean shooting = gamepad2.right_trigger > 0.2;
        boolean reversing = !shooting && gamepad2.b;
        boolean intaking = !shooting && !reversing && gamepad2.left_trigger > 0.2;

        shooter.setFlywheelPower(Shooter.FLYWHEEL_POWER);
        shooter.setGateOpen(shooting);
        if (shooting) {
            intake.setPower(Intake.FULL_POWER);
        } else if (reversing) {
            intake.setPower(-intakePower);
        } else if (intaking) {
            intake.setPower(intakePower);
        } else {
            intake.setPower(0);
        }

        // ===================== Turret: auto-aim at the Hive center =====================
        // Gamepad 2 Square/X toggles auto-aim. Nothing else on Gamepad 2 is read by the turret.
        Pose pose = follower.pose();
        turret.updateTeleOp(pose, gamepad2, telemetry);

        // ===================== Telemetry =====================
        telemetry.addLine("--- Driver 1 ---");
        telemetry.addData("Speed", slowMode ? "SLOW (70%)" : "FULL");
        telemetry.addData("Pose", "x=%.1f y=%.1f h=%.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addLine("--- Driver 2 ---");
        telemetry.addData("Mode", shooting ? "SHOOTING" : reversing ? "REVERSE" : intaking ? "INTAKE" : "idle");
        telemetry.addData("Intake speed", "%.2f", intakePower);
        telemetry.addData("Flywheel", "%.2f (fixed)", Shooter.FLYWHEEL_POWER);
        telemetry.addLine("G1: sticks drive | L1 slow | Share reset fwd");
        telemetry.addLine("G2: L2 intake | O reverse | R2 shoot | □ aim | D-pad U/D intake speed");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stop();
        if (intake != null) intake.stop();
        if (turret != null) turret.stop();
    }
}