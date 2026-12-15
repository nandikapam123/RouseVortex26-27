package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Driver TeleOp: exactly like "Driver TeleOp (1 Driver)" on Gamepad 1, plus Gamepad 2
 * moves the turret by hand, like Turret Servo Test.
 * TURRET: auto-aims at the center of the alliance's Hive (Square/X toggles it).
 * To make it hold straight forward instead, see the three "TURRET" blocks below.
 *
 * INIT (Gamepad 1): Cross/A turret calibration (or confirm the saved one), Square/X redo it,
 * D-pad left/right alliance red/blue, Circle/B confirm practice start pose (if Auton didn't run).
 *
 * Gamepad 1, PlayStation / Xbox names:
 *   Left stick          drive (robot-centric: forward = the way the robot faces)
 *   Right stick X       turn
 *   L1 / LB             slow mode on/off (70% max speed, for parking)
 *   L2 / LT (hold)      intake
 *   Circle / B (hold)   reverse intake
 *   R2 / RT (hold)      SHOOT: opens the ball blocker and runs the transfer at full power
 *   D-pad up / down     intake speed +0.05 / -0.05
 *   Square / X          turret auto-aim on/off (tap twice if it pauses at a cable limit)
 *
 * Gamepad 2 (turret + flywheel speed):
 *   Right stick left/right   turn the turret by hand (power = stick x 0.3)
 *   D-pad left / right       small, slow moves for fine aiming (hold; 0.12 power)
 *   D-pad up / down          flywheel speed +0.02 / -0.02 (starts at Shooter.SHOOTER_POWER)
 *   While Gamepad 2 is turning the turret, it overrides auto-aim; let go and auto-aim
 *   takes over again (if it is on).
 *   WATCH THE WIRES: like Turret Servo Test, manual turning has no cable limits.
 *
 * The flywheel runs from START to the end, starting at Shooter.SHOOTER_POWER (0.75).
 */
@TeleOp(name = "Driver TeleOp")
public class PlanetaryMotorTeleOp extends OpMode {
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

    // ---------- Gamepad 2: manual turret (same as Turret Servo Test) ----------
    private static final double MANUAL_DEADBAND = 0.05;
    private static final double MANUAL_MAX_POWER = 0.3;    // right stick, full push
    private static final double FINE_POWER = 0.12;         // D-pad left/right, small moves
    private CRServo turretServo;          // the same "turret" servo, driven directly
    private boolean wasManual = false;

    private boolean slowMode = false;
    private double intakePower = START_INTAKE_POWER;

    // ---------- Gamepad 2: flywheel speed ----------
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
        turretServo = hardwareMap.tryGet(CRServo.class, "turret");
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
        // AUTO-AIM (on now): alliance on D-pad L/R, confirm practice pose with B, calibrate with A.
        turret.teleOpInit(gamepad1, telemetry);
        // HOLD STRAIGHT: comment out the line above and uncomment the line below.
        // turret.calibrateInInit(gamepad1, telemetry);
        // ===============================================================

        telemetry.addData("Starting pose", fromAuto ? "From Auton" : "Practice start pose");
        telemetry.addLine("Gamepad 1 does everything. Gamepad 2 only turns the turret.");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(startPose);
        follower.update();
        if (fromAuto) storePose.autonomousEndPose = null;

        // ==================== TURRET (2 of 3): START ====================
        // AUTO-AIM (on now):
        turret.startTeleOp();
        // HOLD STRAIGHT: comment out the line above and uncomment the line below.
        // turret.centerAtStart();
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

        // Gamepad 2 D-pad up/down changes the flywheel speed.
        if (gamepad2.dpadUpWasPressed()) flywheelPower += FLYWHEEL_STEP;
        if (gamepad2.dpadDownWasPressed()) flywheelPower -= FLYWHEEL_STEP;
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

        // ===================== Gamepad 2: manual turret =====================
        // D-pad left/right = small, slow moves for fine aiming. Otherwise the right stick.
        double manualPower = 0;
        if (gamepad2.dpad_right) {
            manualPower = FINE_POWER;
        } else if (gamepad2.dpad_left) {
            manualPower = -FINE_POWER;
        } else if (Math.abs(gamepad2.right_stick_x) > MANUAL_DEADBAND) {
            manualPower = gamepad2.right_stick_x * MANUAL_MAX_POWER;
        }
        boolean manual = turretServo != null && manualPower != 0;
        if (manual) {
            if (!wasManual) turret.stop();   // take the servo away from auto-aim
            turretServo.setPower(manualPower);
        } else {
            if (wasManual) turretServo.setPower(0);

            // ==================== TURRET (3 of 3): EVERY LOOP ====================
            // AUTO-AIM (on now): aims at the alliance Hive center. Square/X on Gamepad 1 toggles it.
            turret.updateTeleOp(pose, gamepad1, telemetry);
            // HOLD STRAIGHT: comment out the line above and uncomment the line below.
            // turret.updateHold(telemetry);
            // =====================================================================
        }
        wasManual = manual;


        // ===================== Telemetry =====================
        telemetry.addLine("--- Drive ---");
        telemetry.addData("Speed", slowMode ? "SLOW (70%)" : "FULL");
        telemetry.addData("Pose", "x=%.1f y=%.1f h=%.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addLine("--- Intake / shooting ---");
        telemetry.addData("Mode", shooting ? "SHOOTING" : reversing ? "REVERSE" : intaking ? "INTAKE" : "idle");
        telemetry.addData("Intake speed", "%.2f", intakePower);
        telemetry.addData("Flywheel (G2 D-pad U/D)", "%.2f", flywheelPower);
        telemetry.addLine("--- Turret (Gamepad 2) ---");
        telemetry.addData("Manual turret", turretServo == null ? "no \"turret\" in config"
                : manual ? String.format("MOVING at %.2f", manualPower) : "not moving");
        telemetry.addLine("G1: sticks drive | L1 slow | L2 intake | O reverse | R2 shoot | D-pad U/D intake speed | □ aim");
        telemetry.addLine("G2: right stick turns turret | D-pad L/R small moves | D-pad U/D flywheel speed");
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
        if (turretServo != null) turretServo.setPower(0);
    }
}