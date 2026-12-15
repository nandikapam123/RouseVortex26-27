package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * One-driver TeleOp: everything on Gamepad 1. Same as "Driver TeleOp" otherwise.
 * TURRET: holds straight forward (set in the three "TURRET" blocks below).
 * To switch to auto-aim at the Hive, swap the commented lines in all three blocks.
 *
 * INIT (Gamepad 1): Cross/A turret calibration (or confirm the saved one), Square/X redo it.
 * (With auto-aim switched on, INIT also has D-pad left/right alliance red/blue and
 * Circle/B confirm practice start pose.)
 *
 * Gamepad 1, PlayStation / Xbox names:
 *   Left stick          drive (robot-centric: forward = the way the robot faces)
 *   Right stick X       turn
 *   L1 / LB             slow mode on/off (70% max speed, for parking)
 *   L2 / LT (hold)      intake
 *   Circle / B (hold)   reverse intake
 *   R2 / RT (hold)      SHOOT: opens the ball blocker and runs the transfer at full power
 *   D-pad up / down     intake speed +0.05 / -0.05
 *   D-pad right / left  flywheel (shooter) power +0.02 / -0.02
 *   Square / X          turret auto-aim on/off (only when auto-aim is switched on)
 *
 * The flywheel runs from START to the end, starting at Shooter.SHOOTER_POWER (0.75).
 */
@TeleOp(name = "Driver TeleOp (1 Driver)")
public class OneDriverTeleOp extends OpMode {
    // Flywheel ("pm") + gate ("blocker") live in Shooter; intake/transfer ("intake") lives in
    // Intake. Auton uses the same classes, so names and positions match.
    private static final double START_INTAKE_POWER = 0.8;
    private static final double INTAKE_STEP = 0.05;

    // ---------- Drive ----------
    private static final double SLOW_SPEED = 0.7;        // slow mode = 30% slower than max
    // Left/right were backwards, so both are flipped. If only one was wrong, set that one back to 1.
    private static final double STRAFE_SIGN = -1;   // left stick left/right
    private static final double TURN_SIGN = -1;     // right stick left/right

    private Follower follower;
    private Shooter shooter;
    private Intake intake;
    private boolean fromAuto;
    private Pose startPose;
    private TurretController turret;
    private Servo blocker;

    private boolean slowMode = false;
    private double intakePower = START_INTAKE_POWER;

    // ---------- Flywheel power (D-pad right/left) ----------
    private static final double FLYWHEEL_STEP = 0.02;
    private double flywheelPower = Shooter.SHOOTER_POWER;

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap); // flywheel off, gate closed
        intake = new Intake(hardwareMap);   // intake off
        blocker = hardwareMap.get(Servo.class, "blocker");
        // Full 300-degree range, so the degree numbers in Shooter are real degrees.
        if (blocker instanceof ServoImplEx) {
            ((ServoImplEx) blocker).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        setBlocker(false); // start closed

        follower = Constants.create(hardwareMap);
        turret = new TurretController(hardwareMap);
        // Starts from Auton's end pose if Auton just ran, otherwise the practice start pose.
        Pose end = storePose.autonomousEndPose;
        fromAuto = end != null;
        startPose = fromAuto ? end : storePose.PRACTICE_START_POSE;
        turret.seedTeleOpPose(follower); // sets the same start pose and tells the turret about it
    }

    @Override
    public void init_loop() {
        // Keep setting the start pose until START so the Pinpoint can't throw it away.
        follower.setPose(startPose);
        follower.update();

        // ==================== TURRET (1 of 3): INIT ====================
        // AUTO-AIM: alliance on D-pad L/R, confirm practice pose with B, calibrate with A.
        // turret.teleOpInit(gamepad1, telemetry);
        // HOLD STRAIGHT (on now): calibrate with A (or confirm the saved calibration), X redoes it.
        turret.calibrateInInit(gamepad1, telemetry);
        // ===============================================================

        telemetry.addData("Starting pose", fromAuto ? "From Auton" : "Practice start pose");
        telemetry.addLine("One driver: everything is on Gamepad 1.");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(startPose);
        follower.update();
        if (fromAuto) storePose.autonomousEndPose = null;

        // ==================== TURRET (2 of 3): START ====================
        // AUTO-AIM:
        // turret.startTeleOp();
        // HOLD STRAIGHT (on now): point the turret straight forward and hold it there.
        turret.centerAtStart();
        // ================================================================
        slowMode = false;
        intakePower = START_INTAKE_POWER;
        flywheelPower = Shooter.SHOOTER_POWER;
    }

    @Override
    public void loop() {
        // ===================== Gamepad 1: drivetrain =====================
        if (gamepad1.leftBumperWasPressed()) slowMode = !slowMode;

        double speed = slowMode ? SLOW_SPEED : 1.0;
        // Robot-centric: the stick moves the robot relative to where it is facing.
        follower.manual(
                -gamepad1.left_stick_y * speed,
                STRAFE_SIGN * gamepad1.left_stick_x * speed,
                TURN_SIGN * gamepad1.right_stick_x * speed
        );
        follower.update();

        // ===================== Gamepad 2: intake speed =====================
        if (gamepad1.dpadUpWasPressed()) intakePower += INTAKE_STEP;
        if (gamepad1.dpadDownWasPressed()) intakePower -= INTAKE_STEP;
        intakePower = Math.max(0, Math.min(1, intakePower));

        // ===================== Gamepad 2: shoot / intake / reverse =====================
        // Shoot wins over everything: blocker open + transfer at full power.
        boolean shooting = gamepad1.right_trigger > 0.2;
        boolean reversing = !shooting && gamepad1.b;
        boolean intaking = !shooting && !reversing && gamepad1.left_trigger > 0.2;

        // D-pad right/left changes the flywheel power.
        if (gamepad1.dpadRightWasPressed()) flywheelPower += FLYWHEEL_STEP;
        if (gamepad1.dpadLeftWasPressed()) flywheelPower -= FLYWHEEL_STEP;
        flywheelPower = Math.max(0, Math.min(1, flywheelPower));
        shooter.setPower(flywheelPower);
        setBlocker(shooting);
        if (shooting) {
            intake.setPower(Intake.FULL_POWER);
        } else if (reversing) {
            intake.setPower(-intakePower);
        } else if (intaking) {
            intake.setPower(intakePower);
        } else {
            intake.setPower(0);
        }

        Pose pose = follower.pose();

        // ==================== TURRET (3 of 3): EVERY LOOP ====================
        // AUTO-AIM: aims at the alliance Hive center. Square/X on Gamepad 1 toggles it.
        // turret.updateTeleOp(pose, gamepad1, telemetry);
        // HOLD STRAIGHT (on now): keeps the turret pointing straight forward.
        turret.updateHold(telemetry);
        // =====================================================================


        // ===================== Telemetry =====================
        telemetry.addLine("--- Drive ---");
        telemetry.addData("Speed", slowMode ? "SLOW (70%)" : "FULL");
        telemetry.addData("Pose", "x=%.1f y=%.1f h=%.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addLine("--- Intake / shooting ---");
        telemetry.addData("Mode", shooting ? "SHOOTING" : reversing ? "REVERSE" : intaking ? "INTAKE" : "idle");
        telemetry.addData("Intake speed", "%.2f", intakePower);
        telemetry.addData("Flywheel (D-pad R/L)", "%.2f", flywheelPower);
        telemetry.addLine("Sticks drive | L1 slow | L2 intake | O reverse | R2 shoot | D-pad U/D intake speed | D-pad R/L flywheel");
        telemetry.update();
    }
    private void setBlocker(boolean open) {
        double deg = open ? Shooter.GATE_OPEN_DEG : Shooter.GATE_CLOSED_DEG;
        blocker.setPosition(deg / 300.0);
    }
    @Override
    public void stop() {
        if (shooter != null) shooter.stop();
        if (intake != null) intake.stop();
        if (turret != null) turret.stop();
    }
}